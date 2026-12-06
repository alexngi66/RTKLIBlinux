/*------------------------------------------------------------------------------
* ppp_ar.c : ppp ambiguity resolution (EWL / WL / NL)
*
*          Copyright (C) 2012-2015 by T.TAKASU, All rights reserved.
*          Phase 2D EWL/WL/NL implementation for RTKLIB-EX-LINUX
*
* version : $Revision:$ $Date:$
* history : 2013/03/11  1.0  new
*           2016/05/10  1.1  delete codes
*           2026/12/04  2.0  EWL/WL/NL uncombined & IFLC PPP-AR
*-----------------------------------------------------------------------------*/
#include "rtklib.h"

#define SQR(x)      ((x)*(x))
#define ROUND(x)    ((int)floor((x)+0.5))
#define MIN(x,y)    ((x)<(y)?(x):(y))
#define MAX(x,y)    ((x)>(y)?(x):(y))

#define MAX_SSR_PBIAS_AGE 300.0   /* max age of SSR phase biases (s) */
#define THRES_EWL_SIG     0.25    /* max EWL float std-dev (cycles) */
#define THRES_EWL_FRAC    0.25    /* max EWL fractional residual (cycles) */
#define THRES_WL_SIG      0.25    /* max WL float std-dev (cycles) */
#define THRES_WL_FRAC     0.25    /* max WL fractional residual (cycles) */
#define VAR_AR_CYC        SQR(1E-3) /* tight ambiguity constraint variance (cyc^2) */
#define VAR_AR_M          SQR(1E-4) /* tight ambiguity constraint variance (m^2) */
#define MIN_EWL_LAM       1.2     /* min effective wavelength for EWL (m) */
#define MIN_AR_SATS       4       /* minimum total SD ambiguities for NL LAMBDA */

/* check whether SSR phase bias is available for sat/freq --------------------*/
static int has_ssr_pbias(const obsd_t *obs, int f, const nav_t *nav,
                         int ignore_pbias)
{
    int sat=obs->sat;
    double age;

    if (ignore_pbias) return 1;
    if (sat<=0||sat>MAXSAT||obs->code[f]==CODE_NONE) return 0;
    if (nav->ssr[sat-1].t0[5].time==0) return 0;
    age=fabs(timediff(obs->time,nav->ssr[sat-1].t0[5]));
    return age<=MAX_SSR_PBIAS_AGE;
}
/* check whether satellite/freq is eligible for ambiguity resolution ---------*/
static int sat_freq_ok(const rtk_t *rtk, const obsd_t *obs, int f,
                       const nav_t *nav, double el, int minlock,
                       double elmask, int ignore_pbias)
{
    int sat=obs->sat;

    if (f<0||f>=rtk->opt.nf||el<elmask) return 0;
    if (!rtk->ssat[sat-1].vsat[f]) return 0;
    if ((int)rtk->ssat[sat-1].lock[f]<minlock) return 0;
    if (rtk->ssat[sat-1].slip[f]&(LLI_SLIP|LLI_HALFC)) return 0;
    if (sat2freq(sat,obs->code[f],nav)==0.0) return 0;
    if (!has_ssr_pbias(obs,f,nav,ignore_pbias)) return 0;
    return 1;
}
/* apply sparse linear constraint h^T x = z with variance var_z --------------*/
static int constrain_sparse(double *x, double *P, int nx, const int *idx,
                            const double *val, int nh, double z, double var_z)
{
    double *Ph,hx=0.0,s=var_z,gain;
    int i,j,k;

    if (nh<=0||nx<=0) return 0;
    for (k=0;k<nh;k++) {
        if (idx[k]<0||idx[k]>=nx) return 0;
        hx+=val[k]*x[idx[k]];
    }
    Ph=zeros(nx,1);
    for (i=0;i<nx;i++) {
        double acc=0.0;
        for (k=0;k<nh;k++) {
            acc+=P[i+idx[k]*nx]*val[k];
        }
        Ph[i]=acc;
    }
    for (k=0;k<nh;k++) {
        s+=val[k]*Ph[idx[k]];
    }
    if (s<=1E-12) {
        free(Ph);
        return 0;
    }
    gain=(z-hx)/s;
    for (i=0;i<nx;i++) {
        x[i]+=Ph[i]*gain;
    }
    for (i=0;i<nx;i++) {
        double phi_s=Ph[i]/s;
        for (j=i;j<nx;j++) {
            double v=P[i+j*nx]-phi_s*Ph[j];
            if (i==j&&v<1E-12) v=1E-12;
            P[i+j*nx]=P[j+i*nx]=v;
        }
    }
    free(Ph);
    return 1;
}
/* evaluate mean and variance of sparse linear combination h^T x -------------*/
static void eval_sparse(const double *x, const double *P, int nx,
                        const int *idx, const double *val, int nh,
                        double *mean, double *var)
{
    int a,b;
    double m=0.0,v=0.0;

    for (a=0;a<nh;a++) {
        m+=val[a]*x[idx[a]];
        for (b=0;b<nh;b++) {
            v+=val[a]*P[idx[a]+idx[b]*nx]*val[b];
        }
    }
    *mean=m;
    *var=v>0.0?v:0.0;
}
/* uncombined multi-frequency EWL -> WL -> NL ambiguity resolution -----------*/
static int ppp_ar_uncomb(rtk_t *rtk, const obsd_t *obs, int n, const int *exc,
                         const nav_t *nav, const double *azel, double *xp,
                         double *Pp, int nr, int ignore_pbias)
{
    static const int constel[3]={SYS_GPS,SYS_GAL,SYS_CMP};
    const prcopt_t *opt=&rtk->opt;
    int nx=rtk->nx,nf=opt->nf>NFREQ?NFREQ:opt->nf;
    int minlock=opt->minlock>0?opt->minlock:5;
    double elmask=opt->elmaskar>0.0?opt->elmaskar:opt->elmin;
    double thres=opt->thresar[0]>0.0?opt->thresar[0]:3.0;
    int c,i,j,fa,fb,na=0,info,stat=0;
    int nl_sat[MAXOBS],nl_ref[MAXOBS],nl_f1[MAXOBS],nl_ref_f1[MAXOBS];
    int wl_mask[MAXSAT]={0};
    double nl_lam[MAXOBS],nl_ref_lam[MAXOBS];
    double *a,*Qa,*F,s[2]={0};

    for (c=0;c<3;c++) {
        int sys=constel[c],ref_i=-1,ref_f1=-1;
        double max_el=-1.0;

        /* select highest-elevation reference satellite for this constellation */
        for (i=0;i<n&&i<MAXOBS;i++) {
            int sat=obs[i].sat,f1;
            double el=azel[1+i*2];
            if (exc[i]||satsys(sat,NULL)!=sys) continue;
            f1=sel_primary_freq(obs+i,nav,opt);
            if (!sat_freq_ok(rtk,obs+i,f1,nav,el,minlock,elmask,ignore_pbias)) continue;
            if (xp[nr+MAXSAT*f1+sat-1]==0.0) continue;
            if (el>max_el) {
                max_el=el;
                ref_i=i;
                ref_f1=f1;
            }
        }
        if (ref_i<0) continue;

        /* Stage 1: EWL constraints on secondary band pairs (fa, fb != f1) */
        for (i=0;i<n&&i<MAXOBS;i++) {
            int sat=obs[i].sat,ref_sat=obs[ref_i].sat;
            int f1=sel_primary_freq(obs+i,nav,opt);
            double el=azel[1+i*2];
            if (i==ref_i||exc[i]||satsys(sat,NULL)!=sys) continue;
            if (!sat_freq_ok(rtk,obs+i,f1,nav,el,minlock,elmask,ignore_pbias)) continue;

            for (fa=0;fa<nf;fa++) {
                double frq_a,frq_ra,lam_a;
                if (fa==f1||fa==ref_f1) continue;
                if (!sat_freq_ok(rtk,obs+i,fa,nav,el,minlock,elmask,ignore_pbias)) continue;
                if (!sat_freq_ok(rtk,obs+ref_i,fa,nav,max_el,minlock,elmask,ignore_pbias)) continue;
                frq_a=sat2freq(sat,obs[i].code[fa],nav);
                frq_ra=sat2freq(ref_sat,obs[ref_i].code[fa],nav);
                if (frq_a==0.0||fabs(frq_a-frq_ra)>1.0) continue;
                lam_a=CLIGHT/frq_a;
                if (xp[nr+MAXSAT*fa+sat-1]==0.0||xp[nr+MAXSAT*fa+ref_sat-1]==0.0) continue;

                for (fb=fa+1;fb<nf;fb++) {
                    double frq_b,frq_rb,lam_b,lam_ewl,n_ewl,var_ewl;
                    int idx[4];
                    double val[4];
                    if (fb==f1||fb==ref_f1) continue;
                    if (!sat_freq_ok(rtk,obs+i,fb,nav,el,minlock,elmask,ignore_pbias)) continue;
                    if (!sat_freq_ok(rtk,obs+ref_i,fb,nav,max_el,minlock,elmask,ignore_pbias)) continue;
                    frq_b=sat2freq(sat,obs[i].code[fb],nav);
                    frq_rb=sat2freq(ref_sat,obs[ref_i].code[fb],nav);
                    if (frq_b==0.0||fabs(frq_b-frq_rb)>1.0||fabs(frq_a-frq_b)<1.0) continue;
                    lam_b=CLIGHT/frq_b;
                    lam_ewl=CLIGHT/fabs(frq_a-frq_b);
                    if (lam_ewl<MIN_EWL_LAM) continue;
                    if (xp[nr+MAXSAT*fb+sat-1]==0.0||xp[nr+MAXSAT*fb+ref_sat-1]==0.0) continue;

                    idx[0]=nr+MAXSAT*fa+sat-1;     val[0]= 1.0/lam_a;
                    idx[1]=nr+MAXSAT*fa+ref_sat-1; val[1]=-1.0/lam_a;
                    idx[2]=nr+MAXSAT*fb+sat-1;     val[2]=-1.0/lam_b;
                    idx[3]=nr+MAXSAT*fb+ref_sat-1; val[3]= 1.0/lam_b;
                    eval_sparse(xp,Pp,nx,idx,val,4,&n_ewl,&var_ewl);
                    if (sqrt(var_ewl)<THRES_EWL_SIG&&
                        fabs(n_ewl-ROUND(n_ewl))<THRES_EWL_FRAC) {
                        constrain_sparse(xp,Pp,nx,idx,val,4,ROUND(n_ewl),VAR_AR_CYC);
                    }
                }
            }
        }

        /* Stage 2: WL constraints on primary + secondary bands */
        for (i=0;i<n&&i<MAXOBS;i++) {
            int sat=obs[i].sat,ref_sat=obs[ref_i].sat;
            int f1,f2_tmp,fb;
            double el=azel[1+i*2],frq1,frq_r1,lam1;
            if (i==ref_i||exc[i]||satsys(sat,NULL)!=sys) continue;
            f1=sel_primary_freq(obs+i,nav,opt);
            if (!sat_freq_ok(rtk,obs+i,f1,nav,el,minlock,elmask,ignore_pbias)) continue;
            frq1=sat2freq(sat,obs[i].code[f1],nav);
            frq_r1=sat2freq(ref_sat,obs[ref_i].code[ref_f1],nav);
            if (frq1==0.0||fabs(frq1-frq_r1)>1.0) continue;
            lam1=CLIGHT/frq1;
            if (xp[nr+MAXSAT*f1+sat-1]==0.0||xp[nr+MAXSAT*ref_f1+ref_sat-1]==0.0) continue;

            if (sel_iflc_pair(obs+i,nav,opt,&f1,&f2_tmp)) {
                (void)f2_tmp;
            }
            for (fb=0;fb<nf;fb++) {
                double frq_b,frq_rb,lam_b,n_wl,var_wl;
                int idx[4];
                double val[4];
                if (fb==f1||fb==ref_f1) continue;
                if (!sat_freq_ok(rtk,obs+i,fb,nav,el,minlock,elmask,ignore_pbias)) continue;
                if (!sat_freq_ok(rtk,obs+ref_i,fb,nav,max_el,minlock,elmask,ignore_pbias)) continue;
                frq_b=sat2freq(sat,obs[i].code[fb],nav);
                frq_rb=sat2freq(ref_sat,obs[ref_i].code[fb],nav);
                if (frq_b==0.0||fabs(frq_b-frq_rb)>1.0||fabs(frq1-frq_b)<1.0) continue;
                lam_b=CLIGHT/frq_b;
                if (xp[nr+MAXSAT*fb+sat-1]==0.0||xp[nr+MAXSAT*fb+ref_sat-1]==0.0) continue;

                idx[0]=nr+MAXSAT*f1+sat-1;         val[0]= 1.0/lam1;
                idx[1]=nr+MAXSAT*ref_f1+ref_sat-1; val[1]=-1.0/lam1;
                idx[2]=nr+MAXSAT*fb+sat-1;         val[2]=-1.0/lam_b;
                idx[3]=nr+MAXSAT*fb+ref_sat-1;     val[3]= 1.0/lam_b;
                eval_sparse(xp,Pp,nx,idx,val,4,&n_wl,&var_wl);
                if (sqrt(var_wl)<THRES_WL_SIG&&
                    fabs(n_wl-ROUND(n_wl))<THRES_WL_FRAC) {
                    if (constrain_sparse(xp,Pp,nx,idx,val,4,ROUND(n_wl),VAR_AR_CYC)) {
                        wl_mask[sat-1]|=(1<<fb);
                        wl_mask[ref_sat-1]|=(1<<fb);
                    }
                }
            }

            /* collect primary-band SD ambiguity for Stage 3 NL LAMBDA */
            if (na<MAXOBS) {
                nl_sat[na]=sat;
                nl_ref[na]=ref_sat;
                nl_f1[na]=f1;
                nl_ref_f1[na]=ref_f1;
                nl_lam[na]=lam1;
                nl_ref_lam[na]=CLIGHT/frq_r1;
                na++;
            }
        }
    }

    if (na<MIN_AR_SATS) return 0;

    a=mat(na,1); Qa=zeros(na,na); F=mat(na,2);
    for (i=0;i<na;i++) {
        int i_s=nr+MAXSAT*nl_f1[i]+nl_sat[i]-1;
        int i_r=nr+MAXSAT*nl_ref_f1[i]+nl_ref[i]-1;
        a[i]=xp[i_s]/nl_lam[i]-xp[i_r]/nl_ref_lam[i];
    }
    for (i=0;i<na;i++) {
        int i_s=nr+MAXSAT*nl_f1[i]+nl_sat[i]-1;
        int i_r=nr+MAXSAT*nl_ref_f1[i]+nl_ref[i]-1;
        double ci_s= 1.0/nl_lam[i], ci_r=-1.0/nl_ref_lam[i];
        for (j=i;j<na;j++) {
            int j_s=nr+MAXSAT*nl_f1[j]+nl_sat[j]-1;
            int j_r=nr+MAXSAT*nl_ref_f1[j]+nl_ref[j]-1;
            double cj_s= 1.0/nl_lam[j], cj_r=-1.0/nl_ref_lam[j];
            double q=ci_s*cj_s*Pp[i_s+j_s*nx]
                    +ci_s*cj_r*Pp[i_s+j_r*nx]
                    +ci_r*cj_s*Pp[i_r+j_s*nx]
                    +ci_r*cj_r*Pp[i_r+j_r*nx];
            Qa[i+j*na]=Qa[j+i*na]=q;
        }
        if (Qa[i+i*na]<1E-12) Qa[i+i*na]=1E-12;
    }

    info=lambda(na,2,a,Qa,F,s);
    if (info==0&&s[0]>0.0) {
        double ratio=s[1]/s[0];
        rtk->sol.ratio=(float)MIN(ratio,999.9);
        if (ratio>=thres) {
            stat=1;
            for (i=0;i<na;i++) {
                int idx[2];
                double val[2];
                idx[0]=nr+MAXSAT*nl_f1[i]+nl_sat[i]-1;
                idx[1]=nr+MAXSAT*nl_ref_f1[i]+nl_ref[i]-1;
                val[0]= 1.0/nl_lam[i];
                val[1]=-1.0/nl_ref_lam[i];
                if (!constrain_sparse(xp,Pp,nx,idx,val,2,F[i],VAR_AR_CYC)) {
                    stat=0;
                    break;
                }
            }
            if (stat) {
                for (i=0;i<na;i++) {
                    rtk->ssat[nl_sat[i]-1].fix[nl_f1[i]]=2;
                    rtk->ssat[nl_ref[i]-1].fix[nl_ref_f1[i]]=2;
                    for (fb=0;fb<nf;fb++) {
                        if (wl_mask[nl_sat[i]-1]&(1<<fb)) rtk->ssat[nl_sat[i]-1].fix[fb]=2;
                        if (wl_mask[nl_ref[i]-1]&(1<<fb)) rtk->ssat[nl_ref[i]-1].fix[fb]=2;
                    }
                }
            }
        }
    }
    free(a); free(Qa); free(F);
    return stat;
}
/* Melbourne-Wubbena widelane + NL LAMBDA for IONOOPT_IFLC ------------------*/
static int ppp_ar_iflc(rtk_t *rtk, const obsd_t *obs, int n, const int *exc,
                       const nav_t *nav, const double *azel, double *xp,
                       double *Pp, int nr, int ignore_pbias)
{
    static const int constel[3]={SYS_GPS,SYS_GAL,SYS_CMP};
    const prcopt_t *opt=&rtk->opt;
    int nx=rtk->nx,minlock=opt->minlock>0?opt->minlock:5;
    double elmask=opt->elmaskar>0.0?opt->elmaskar:opt->elmin;
    double thres=opt->thresar[0]>0.0?opt->thresar[0]:3.0;
    double mw_val[MAXOBS]={0},mw_sig[MAXOBS]={0},frq1_obs[MAXOBS]={0},frq2_obs[MAXOBS]={0};
    int valid[MAXOBS]={0};
    int c,i,j,na=0,info,stat=0;
    int nl_sat[MAXOBS],nl_ref[MAXOBS];
    double nl_lam[MAXOBS],nl_zofs[MAXOBS];
    double *a,*Qa,*F,s[2]={0};

    /* update smoothed MW widelane per observed satellite */
    for (i=0;i<n&&i<MAXOBS;i++) {
        int sat=obs[i].sat,f1,f2,sys=satsys(sat,NULL);
        double el=azel[1+i*2],P1,P2,L1,L2,f_1,f_2,mw,v_mw;
        ambc_t *amb=rtk->ambc+sat-1;

        if (exc[i]||el<elmask||(sys!=SYS_GPS&&sys!=SYS_GAL&&sys!=SYS_CMP)) continue;
        if (!sel_iflc_pair(obs+i,nav,opt,&f1,&f2)) continue;
        if (!sat_freq_ok(rtk,obs+i,f1,nav,el,minlock,elmask,ignore_pbias)) continue;
        if (!sat_freq_ok(rtk,obs+i,f2,nav,el,minlock,elmask,ignore_pbias)) continue;
        if (xp[nr+sat-1]==0.0) continue;

        f_1=sat2freq(sat,obs[i].code[f1],nav);
        f_2=sat2freq(sat,obs[i].code[f2],nav);
        if (f_1==0.0||f_2==0.0||fabs(f_1-f_2)<1.0) continue;

        P1=obs[i].P[f1]; P2=obs[i].P[f2];
        L1=obs[i].L[f1]; L2=obs[i].L[f2];
        if (P1==0.0||P2==0.0||L1==0.0||L2==0.0) continue;

        if (opt->sateph==EPHOPT_SSRAPC||opt->sateph==EPHOPT_SSRCOM) {
            P1-=nav->ssr[sat-1].cbias[obs[i].code[f1]-1];
            P2-=nav->ssr[sat-1].cbias[obs[i].code[f2]-1];
        }
        else {
            P1-=code2bias(nav,sys,sat,obs[i].code[f1],1);
            P2-=code2bias(nav,sys,sat,obs[i].code[f2],1);
        }
        mw=(L1-L2)-(f_1*P1+f_2*P2)*(f_1-f_2)/((f_1+f_2)*CLIGHT);
        v_mw=SQR(0.5/sin(MAX(el,5.0*D2R)));

        if ((rtk->ssat[sat-1].slip[f1]&(LLI_SLIP|LLI_HALFC))||
            (rtk->ssat[sat-1].slip[f2]&(LLI_SLIP|LLI_HALFC))||
            amb->n[0]==0||fabs(timediff(obs[i].time,amb->epoch[0]))>30.0) {
            amb->n[0]=1;
            amb->LC[0]=mw;
            amb->LCv[0]=v_mw;
        }
        else {
            amb->n[0]++;
            amb->LC[0]+=(mw-amb->LC[0])/amb->n[0];
            amb->LCv[0]+=(v_mw-amb->LCv[0])/amb->n[0];
        }
        amb->epoch[0]=obs[i].time;
        mw_val[i]=amb->LC[0];
        mw_sig[i]=sqrt(amb->LCv[0]/amb->n[0]);
        frq1_obs[i]=f_1;
        frq2_obs[i]=f_2;
        valid[i]=1;
    }

    for (c=0;c<3;c++) {
        int sys=constel[c],ref_i=-1;
        double max_el=-1.0;

        for (i=0;i<n&&i<MAXOBS;i++) {
            if (!valid[i]||satsys(obs[i].sat,NULL)!=sys) continue;
            if (azel[1+i*2]>max_el) {
                max_el=azel[1+i*2];
                ref_i=i;
            }
        }
        if (ref_i<0) continue;

        for (i=0;i<n&&i<MAXOBS;i++) {
            double dmw,sig_dmw,lam_nl,coeff;
            int i_wl;
            if (i==ref_i||!valid[i]||satsys(obs[i].sat,NULL)!=sys) continue;
            if (fabs(frq1_obs[i]-frq1_obs[ref_i])>1.0||
                fabs(frq2_obs[i]-frq2_obs[ref_i])>1.0) continue;
            dmw=mw_val[i]-mw_val[ref_i];
            sig_dmw=sqrt(SQR(mw_sig[i])+SQR(mw_sig[ref_i]));
            if (sig_dmw>=THRES_WL_SIG||fabs(dmw-ROUND(dmw))>=THRES_WL_FRAC) continue;

            i_wl=ROUND(dmw);
            lam_nl=CLIGHT/(frq1_obs[i]+frq2_obs[i]);
            coeff=frq2_obs[i]/(frq1_obs[i]-frq2_obs[i]);

            if (na<MAXOBS) {
                nl_sat[na]=obs[i].sat;
                nl_ref[na]=obs[ref_i].sat;
                nl_lam[na]=lam_nl;
                nl_zofs[na]=coeff*i_wl;
                na++;
            }
        }
    }

    if (na<MIN_AR_SATS) return 0;

    a=mat(na,1); Qa=zeros(na,na); F=mat(na,2);
    for (i=0;i<na;i++) {
        int i_s=nr+nl_sat[i]-1,i_r=nr+nl_ref[i]-1;
        a[i]=(xp[i_s]-xp[i_r])/nl_lam[i]-nl_zofs[i];
    }
    for (i=0;i<na;i++) {
        int i_s=nr+nl_sat[i]-1,i_r=nr+nl_ref[i]-1;
        double ci=1.0/nl_lam[i];
        for (j=i;j<na;j++) {
            int j_s=nr+nl_sat[j]-1,j_r=nr+nl_ref[j]-1;
            double cj=1.0/nl_lam[j];
            double q=ci*cj*(Pp[i_s+j_s*nx]-Pp[i_s+j_r*nx]
                           -Pp[i_r+j_s*nx]+Pp[i_r+j_r*nx]);
            Qa[i+j*na]=Qa[j+i*na]=q;
        }
        if (Qa[i+i*na]<1E-12) Qa[i+i*na]=1E-12;
    }

    info=lambda(na,2,a,Qa,F,s);
    if (info==0&&s[0]>0.0) {
        double ratio=s[1]/s[0];
        rtk->sol.ratio=(float)MIN(ratio,999.9);
        if (ratio>=thres) {
            stat=1;
            for (i=0;i<na;i++) {
                int idx[2];
                double val[2]={1.0,-1.0};
                double z_m=nl_lam[i]*(F[i]+nl_zofs[i]);
                idx[0]=nr+nl_sat[i]-1;
                idx[1]=nr+nl_ref[i]-1;
                if (!constrain_sparse(xp,Pp,nx,idx,val,2,z_m,VAR_AR_M)) {
                    stat=0;
                    break;
                }
            }
            if (stat) {
                for (i=0;i<na;i++) {
                    rtk->ssat[nl_sat[i]-1].fix[0]=2;
                    rtk->ssat[nl_ref[i]-1].fix[0]=2;
                }
            }
        }
    }
    free(a); free(Qa); free(F);
    return stat;
}
/* ambiguity resolution in ppp -----------------------------------------------*/
extern int ppp_ar(rtk_t *rtk, const obsd_t *obs, int n, int *exc,
                  const nav_t *nav, const double *azel, double *x, double *P)
{
    const prcopt_t *opt=&rtk->opt;
    int nf,nr,ignore_pbias;

    if (opt->modear==ARMODE_OFF||n<=0) return 0;

    nf=opt->ionoopt==IONOOPT_IFLC?1:opt->nf;
    nr=pppnx(opt)-nf*MAXSAT;
    if (nr<0||rtk->nx!=pppnx(opt)) return 0;

    ignore_pbias=strstr(opt->pppopt,"-AR_NOPBIAS")!=NULL;

    if (opt->ionoopt==IONOOPT_IFLC) {
        return ppp_ar_iflc(rtk,obs,n,exc,nav,azel,x,P,nr,ignore_pbias);
    }
    return ppp_ar_uncomb(rtk,obs,n,exc,nav,azel,x,P,nr,ignore_pbias);
}
