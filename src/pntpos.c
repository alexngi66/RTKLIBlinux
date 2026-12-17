/*------------------------------------------------------------------------------
* pntpos.c : standard positioning
*
*          Copyright (C) 2007-2020 by T.TAKASU, All rights reserved.
*
* version : $Revision:$ $Date:$
* history : 2010/07/28 1.0  moved from rtkcmn.c
*                           changed api:
*                               pntpos()
*                           deleted api:
*                               pntvel()
*           2011/01/12 1.1  add option to include unhealthy satellite
*                           reject duplicated observation data
*                           changed api: ionocorr()
*           2011/11/08 1.2  enable snr mask for single-mode (rtklib_2.4.1_p3)
*           2012/12/25 1.3  add variable snr mask
*           2014/05/26 1.4  support galileo and beidou
*           2015/03/19 1.5  fix bug on ionosphere correction for GLO and BDS
*           2018/10/10 1.6  support api change of satexclude()
*           2020/11/30 1.7  support NavIC/IRNSS in pntpos()
*                           no support IONOOPT_LEX option in ioncorr()
*                           improve handling of TGD correction for each system
*                           use E1-E5b for Galileo dual-freq iono-correction
*                           use API sat2freq() to get carrier frequency
*                           add output of velocity estimation error in estvel()
*-----------------------------------------------------------------------------*/
#include "rtklib.h"

/* constants/macros ----------------------------------------------------------*/

#define SQR(x)      ((x)*(x))
#define MAX(x,y)    ((x)>=(y)?(x):(y))

#define QZSDT /* enable GPS-QZS time offset estimation */
#ifdef QZSDT
#define NX          (4+5)       /* # of estimated parameters */
#else
#define NX          (4+4)       /* # of estimated parameters */
#endif
#define MAXITR      10          /* max number of iteration for point pos */
#define ERR_ION     5.0         /* ionospheric delay Std (m) */
#define ERR_TROP    3.0         /* tropspheric delay Std (m) */
#define ERR_SAAS    0.3         /* Saastamoinen model error Std (m) */
#define ERR_BRDCI   0.5         /* broadcast ionosphere model error factor */
#define ERR_CBIAS   0.3         /* code bias error Std (m) */
#define REL_HUMI    0.7         /* relative humidity for Saastamoinen model */
#define MIN_EL      (5.0*D2R)   /* min elevation for measurement error (rad) */
# define MAX_GDOP   30          /* max gdop for valid solution  */

/* pseudorange measurement error variance ------------------------------------*/
static double varerr(const prcopt_t *opt, const obsd_t *obs, double el, int sys,
                     int f1, const nav_t *nav)
{
    double fact=1.0,varr,er;
    sat_qual_info_t sq;

    switch (sys) {
        case SYS_GPS: fact *= EFACT_GPS; break;
        case SYS_GLO: fact *= EFACT_GLO; break;
        case SYS_SBS: fact *= EFACT_SBS; break;
        case SYS_CMP: fact *= EFACT_CMP; break;
        case SYS_QZS: fact *= EFACT_QZS; break;
        case SYS_IRN: fact *= EFACT_IRN; break;
        default:      fact *= EFACT_GPS; break;
    }
    if (el<MIN_EL) el=MIN_EL;
    if (f1<0||f1>=NFREQ) f1=0;
    sat_qual_classify(obs->sat,obs->time,nav,&sq);
    fact*=(sq.hw_factor>1.0?sq.hw_factor:1.0)*sat_qual_sig_factor(sys,obs->code[f1],1);
    er=opt->eratio[f1]>0.0?opt->eratio[f1]:opt->eratio[0];
    /* var = R^2*(a^2 + (b^2/sin(el) + c^2*(10^(0.1*(snr_max-snr)))) + (d*rcv_std)^2) */
    varr=SQR(opt->err[1])+SQR(opt->err[2])/sin(el);
    if (opt->err[6]>0.0) {  /* if snr term not zero */
        varr+=SQR(opt->err[6])*pow(10,0.1*MAX(opt->err[5]-obs->SNR[f1],0));
    }
    varr*=SQR(er);
    if (opt->err[7]>0.0) {
        varr+=SQR(opt->err[7]*obs->Pstd[f1]);
    }
    if (sys==SYS_GPS&&f1==2&&opt->sateph<EPHOPT_SSRAPC) {
        varr+=sq.l5_ifcb_var;
    }
    if (opt->ionoopt==IONOOPT_IFLC) varr*=SQR(3.0); /* iono-free */
    return SQR(fact)*varr;
}
/* get group delay parameter (m) ---------------------------------------------*/
static double gettgd(int sat, const nav_t *nav, int type)
{
    int i,sys=satsys(sat,NULL);
    
    if (sys==SYS_GLO) {
        for (i=0;i<nav->ng;i++) {
            if (nav->geph[i].sat==sat) break;
        }
        return (i>=nav->ng)?0.0:-nav->geph[i].dtaun*CLIGHT;
    }
    else {
        for (i=0;i<nav->n;i++) {
            if (nav->eph[i].sat==sat) break;
        }
        return (i>=nav->n)?0.0:nav->eph[i].tgd[type]*CLIGHT;
    }
}
/* BDS group delay lookup by observation code --------------------------------*/
static double bds_tgd(int sat, const nav_t *nav, uint8_t code)
{
    switch (code) {
        case CODE_L2I: return gettgd(sat,nav,0);                         /* TGD_B1I */
        case CODE_L7I:
        case CODE_L7D:
        case CODE_L7P:
        case CODE_L7Z: return gettgd(sat,nav,1);                         /* TGD_B2I/B2b */
        case CODE_L1P:
        case CODE_L1X: return gettgd(sat,nav,2);                         /* TGD_B1Cp */
        case CODE_L1D: return gettgd(sat,nav,2)+gettgd(sat,nav,4);       /* TGD_B1Cp+ISC_B1Cd */
        case CODE_L5P:
        case CODE_L5X: return gettgd(sat,nav,3);                         /* TGD_B2ap */
        case CODE_L5D: return gettgd(sat,nav,3)+gettgd(sat,nav,5);       /* TGD_B2ap+ISC_B2ad */
        default:       return 0.0;                                       /* B3I ref clock */
    }
}
/* test SNR mask -------------------------------------------------------------*/
static int snrmask(const obsd_t *obs, const nav_t *nav, const double *azel,
                   const prcopt_t *opt)
{
    int f1=sel_primary_freq(obs,nav,opt),f2;

    if (f1<0||testsnr(0,f1,azel[1],obs->SNR[f1],&opt->snrmask)) {
        return 0;
    }
    if (opt->ionoopt==IONOOPT_IFLC) {
        if (!sel_iflc_pair(obs,nav,opt,&f1,&f2)) return 0;
        if (testsnr(0,f2,azel[1],obs->SNR[f2],&opt->snrmask)) return 0;
    }
    return 1;
}
/* single-frequency pseudorange with code/group-delay bias correction ------*/
static double prange_single(const obsd_t *obs, const nav_t *nav,
                            const prcopt_t *opt, int f1, double *var)
{
    double P1,gamma,b1;
    int sat=obs->sat,sys=satsys(sat,NULL);

    if (f1<0||f1>=NFREQ) return 0.0;
    P1=obs->P[f1];
    if (P1==0.0) return 0.0;
    int use_ssr=(opt->sateph==EPHOPT_SSRAPC||opt->sateph==EPHOPT_SSRCOM)&&
                nav->ssr[sat-1].t0[0].time!=0&&nav->ssr[sat-1].t0[1].time!=0&&
                (nav->ssr[sat-1].t0[4].time!=0||
                 nav->ssr[sat-1].cbias[obs->code[f1]-1]!=0.0)&&
                (!opt->ssr_coast||
                 fabs(timediff(obs->time,nav->ssr[sat-1].t0[1]))<=opt->ssr_coast_max);
    if (use_ssr) {
        P1-=nav->ssr[sat-1].cbias[obs->code[f1]-1];
        *var=SQR(ERR_CBIAS);
        return P1;
    }
    P1-=code2bias(nav,sys,sat,obs->code[f1],0);
    *var=SQR(ERR_CBIAS);

    if (sys==SYS_GPS||sys==SYS_QZS) {
        b1=gettgd(sat,nav,0); /* TGD (m) */
        if (f1==2) {
            double isc=0.0;
            if      (obs->code[f1]==CODE_L5I) isc=gettgd(sat,nav,3);
            else if (obs->code[f1]==CODE_L5Q) isc=gettgd(sat,nav,4);
            else if (obs->code[f1]==CODE_L5X) {
                double i5=gettgd(sat,nav,3),q5=gettgd(sat,nav,4);
                isc=(i5!=0.0&&q5!=0.0)?0.5*(i5+q5):(i5!=0.0?i5:q5);
            }
            if (isc!=0.0) b1-=isc;
            else          b1*=SQR(FREQL1/FREQL2);
        }
        return P1-b1;
    }
    else if (sys==SYS_GLO) {
        gamma=SQR(FREQ1_GLO/FREQ2_GLO);
        b1=gettgd(sat,nav,0); /* -dtaun (m) */
        return P1-b1/(gamma-1.0);
    }
    else if (sys==SYS_GAL) {
        if (f1==2) {
            double gamma_e5a=SQR(FREQL1/FREQL5);
            if (getseleph(SYS_GAL)) b1=gamma_e5a*gettgd(sat,nav,0);
            else                    b1=gamma_e5a*gettgd(sat,nav,0)+
                                       (gettgd(sat,nav,1)-gettgd(sat,nav,0));
        }
        else {
            if (getseleph(SYS_GAL)) b1=gettgd(sat,nav,0); /* BGD_E1E5a */
            else                    b1=gettgd(sat,nav,1); /* BGD_E1E5b */
        }
        return P1-b1;
    }
    else if (sys==SYS_CMP) {
        b1=bds_tgd(sat,nav,obs->code[f1]);
        return P1-b1;
    }
    else if (sys==SYS_IRN) {
        gamma=SQR(FREQs/FREQL5);
        b1=gettgd(sat,nav,0); /* TGD (m) */
        return P1-gamma*b1;
    }
    return P1;
}
/* iono-free or "pseudo iono-free" pseudorange with code bias correction -----*/
static double prange(const obsd_t *obs, const nav_t *nav, const prcopt_t *opt,
                     double *var)
{
    double P1,P2,freq1,freq2,gamma,b1,b2;
    int sat,sys,f1,f2;

    sat=obs->sat;
    sys=satsys(sat,NULL);
    *var=0.0;

    if (opt->ionoopt==IONOOPT_IFLC) { /* dual-frequency */
        if (!sel_iflc_pair(obs,nav,opt,&f1,&f2)) return 0.0;
        P1=obs->P[f1]; P2=obs->P[f2];
        if (P1==0.0||P2==0.0) return 0.0;
        freq1=sat2freq(sat,obs->code[f1],nav);
        freq2=sat2freq(sat,obs->code[f2],nav);
        if (freq1==0.0||freq2==0.0) return 0.0;

        int use_ssr=(opt->sateph==EPHOPT_SSRAPC||opt->sateph==EPHOPT_SSRCOM)&&
                    nav->ssr[sat-1].t0[0].time!=0&&nav->ssr[sat-1].t0[1].time!=0&&
                    (nav->ssr[sat-1].t0[4].time!=0||
                     nav->ssr[sat-1].cbias[obs->code[f1]-1]!=0.0||
                     nav->ssr[sat-1].cbias[obs->code[f2]-1]!=0.0)&&
                    (!opt->ssr_coast||
                     fabs(timediff(obs->time,nav->ssr[sat-1].t0[1]))<=opt->ssr_coast_max);
        gamma=SQR(freq1/freq2);
        if (use_ssr) {
            P1-=nav->ssr[sat-1].cbias[obs->code[f1]-1];
            P2-=nav->ssr[sat-1].cbias[obs->code[f2]-1];
            return (P2-gamma*P1)/(1.0-gamma);
        }
        P1-=code2bias(nav,sys,sat,obs->code[f1],0);
        if (sys!=SYS_GAL||f2!=1) { /* skip GAL P2 code bias for now to match previous version */
            P2-=code2bias(nav,sys,sat,obs->code[f2],0);
        }

        if (sys==SYS_GAL) {
            if (f2==1&&getseleph(SYS_GAL)) { /* F/NAV on E5b */
                P2-=gettgd(sat,nav,0)-gettgd(sat,nav,1); /* BGD_E5aE5b */
            }
            else if (f2==2&&!getseleph(SYS_GAL)) { /* I/NAV (E5b ref) on E5a */
                P2-=gettgd(sat,nav,1)-gettgd(sat,nav,0);
            }
            return (P2-gamma*P1)/(1.0-gamma);
        }
        else if (sys==SYS_CMP) {
            b1=bds_tgd(sat,nav,obs->code[f1]);
            b2=bds_tgd(sat,nav,obs->code[f2]);
            return ((P2-gamma*P1)-(b2-gamma*b1))/(1.0-gamma);
        }
        return (P2-gamma*P1)/(1.0-gamma);
    }
    else { /* single-freq (L1/E1/B1I/B1C/...) */
        if ((f1=sel_primary_freq(obs,nav,opt))<0) return 0.0;
        return prange_single(obs,nav,opt,f1,var);
    }
}
/* ionospheric correction ------------------------------------------------------
* compute ionospheric correction
* args   : gtime_t time     I   time
*          nav_t  *nav      I   navigation data
*          int    sat       I   satellite number
*          double *pos      I   receiver position {lat,lon,h} (rad|m)
*          double *azel     I   azimuth/elevation angle {az,el} (rad)
*          int    ionoopt   I   ionospheric correction option (IONOOPT_???)
*          double *ion      O   ionospheric delay (L1) (m)
*          double *var      O   ionospheric delay (L1) variance (m^2)
* return : status(1:ok,0:error)
*-----------------------------------------------------------------------------*/
extern int ionocorr(gtime_t time, const nav_t *nav, int sat, const double *pos,
                    const double *azel, int ionoopt, double *ion, double *var)
{
    int err=0;

    char tstr[40];
    trace(4,"ionocorr: time=%s opt=%d sat=%2d pos=%.3f %.3f azel=%.3f %.3f\n",
          time2str(time,tstr,3),ionoopt,sat,pos[0]*R2D,pos[1]*R2D,azel[0]*R2D,
          azel[1]*R2D);
    
    /* SBAS ionosphere model */
    if (ionoopt==IONOOPT_SBAS) {
        if (sbsioncorr(time,nav,pos,azel,ion,var)) return 1;
        err=1;
    }
    /* IONEX TEC model */
    if (ionoopt==IONOOPT_TEC) {
        if (iontec(time,nav,pos,azel,1,ion,var)) return 1;
        err=1;
    }
    /* QZSS broadcast ionosphere model */
    if (ionoopt==IONOOPT_QZS&&norm(nav->ion_qzs,8)>0.0) {
        *ion=ionmodel(time,nav->ion_qzs,pos,azel);
        *var=SQR(*ion*ERR_BRDCI);
        return 1;
    }
    /* GPS broadcast ionosphere model */
    if (ionoopt==IONOOPT_BRDC||err==1) {
        *ion=ionmodel(time,nav->ion_gps,pos,azel);
        *var=SQR(*ion*ERR_BRDCI);
        return 1;
    }
    *ion=0.0;
    *var=ionoopt==IONOOPT_OFF?SQR(ERR_ION):0.0;
    return 1;
}
/* tropospheric correction -----------------------------------------------------
* compute tropospheric correction
* args   : gtime_t time     I   time
*          nav_t  *nav      I   navigation data
*          double *pos      I   receiver position {lat,lon,h} (rad|m)
*          double *azel     I   azimuth/elevation angle {az,el} (rad)
*          int    tropopt   I   tropospheric correction option (TROPOPT_???)
*          double *trp      O   tropospheric delay (m)
*          double *var      O   tropospheric delay variance (m^2)
* return : status(1:ok,0:error)
*-----------------------------------------------------------------------------*/
extern int tropcorr(gtime_t time, const nav_t *nav, const double *pos,
                    const double *azel, int tropopt, double *trp, double *var)
{
    (void)nav;
    char tstr[40];
    trace(4,"tropcorr: time=%s opt=%d pos=%.3f %.3f azel=%.3f %.3f\n",
          time2str(time,tstr,3),tropopt,pos[0]*R2D,pos[1]*R2D,azel[0]*R2D,
          azel[1]*R2D);
    
    /* Saastamoinen model */
    if (tropopt==TROPOPT_SAAS||tropopt==TROPOPT_EST||tropopt==TROPOPT_ESTG) {
        *trp=tropmodel(time,pos,azel,REL_HUMI);
        *var=SQR(ERR_SAAS/(sin(azel[1])+0.1));
        return 1;
    }
    /* SBAS (MOPS) troposphere model */
    if (tropopt==TROPOPT_SBAS) {
        *trp=sbstropcorr(time,pos,azel,var);
        return 1;
    }
    /* no correction */
    *trp=0.0;
    *var=tropopt==TROPOPT_OFF?SQR(ERR_TROP):0.0;
    return 1;
}
/* pseudorange residuals -----------------------------------------------------*/
static int rescode(int iter, const obsd_t *obs, int n, const double *rs,
                   const double *dts, const double *vare, const int *svh,
                   const nav_t *nav, const double *x, const prcopt_t *opt,
                   double *v, double *H, double *var,
                   double *azel, int *vsat, double *resp, int *ns,
                   double *rscale)
{
    gtime_t time;
    double r,freq,dion=0.0,dtrp=0.0,vmeas,vion=0.0,vtrp=0.0,rr[3],pos[3],dtr,e[3],P;
    int i,j,nv=0,sat,sys,mask[NX-3]={0};

    for (i=0;i<3;i++) rr[i]=x[i];
    dtr=x[3];
    
    ecef2pos(rr,pos);
    trace(3,"rescode: rr=%.3f %.3f %.3f\n",rr[0], rr[1], rr[2]);
    
    for (i=*ns=0;i<n&&i<MAXOBS;i++) {
        vsat[i]=0; azel[i*2]=azel[1+i*2]=resp[i]=0.0;
        time=obs[i].time;
        sat=obs[i].sat;
        if (!(sys=satsys(sat,NULL))) continue;
        
        /* reject duplicated observation data */
        if (i<n-1&&i<MAXOBS-1&&sat==obs[i+1].sat) {
            char tstr[40];
            trace(2,"duplicated obs data %s sat=%d\n",time2str(time,tstr,3),sat);
            i++;
            continue;
        }
        /* excluded satellite? */
        if (satexclude(sat,vare[i],svh[i],opt)) continue;
        if (opt->osnma_mode==2&&sys==SYS_GAL&&
            (nav->osnma_auth[sat-1]==AUTH_FAILED||
             nav->osnma_auth[sat-1]==AUTH_SPOOFED)) continue;
        
        /* geometric distance and elevation mask*/
        if ((r=geodist(rs+i*6,rr,e))<=0.0) continue;
        if (satazel(pos,e,azel+i*2)<opt->elmin) continue;
        
        int f1=sel_primary_freq(obs+i,nav,opt);
        if (f1<0) continue;

        if (iter>0) {
            /* test SNR mask */
            if (!snrmask(obs+i,nav,azel+i*2,opt)) continue;
        
            /* ionospheric correction */
            if (!ionocorr(time,nav,sat,pos,azel+i*2,opt->ionoopt,&dion,&vion)) {
                continue;
            }
            if ((freq=sat2freq(sat,obs[i].code[f1],nav))==0.0) continue;
            /* Convert from FREQL1 to freq */
            dion*=SQR(FREQL1/freq);
            vion*=SQR(SQR(FREQL1/freq));
        
            /* tropospheric correction */
            if (!tropcorr(time,nav,pos,azel+i*2,opt->tropopt,&dtrp,&vtrp)) {
                continue;
            }
        }
        /* pseudorange with code bias correction */
        if ((P=prange(obs+i,nav,opt,&vmeas))==0.0) continue;
        
        /* pseudorange residual */
        v[nv]=P-(r+dtr-CLIGHT*dts[i*2]+dion+dtrp);
        trace(4,"sat=%d: v=%.3f P=%.3f r=%.3f dtr=%.6f dts=%.6f dion=%.3f dtrp=%.3f\n",
            sat,v[nv],P,r,dtr,dts[i*2],dion,dtrp);
        
        /* design matrix */
        for (j=0;j<NX;j++) {
            H[j+nv*NX]=j<3?-e[j]:(j==3?1.0:0.0);
        }
        /* time system offset and receiver bias correction */
        if      (sys==SYS_GLO) {v[nv]-=x[4]; H[4+nv*NX]=1.0; mask[1]=1;}
        else if (sys==SYS_GAL) {v[nv]-=x[5]; H[5+nv*NX]=1.0; mask[2]=1;}
        else if (sys==SYS_CMP) {v[nv]-=x[6]; H[6+nv*NX]=1.0; mask[3]=1;}
        else if (sys==SYS_IRN) {v[nv]-=x[7]; H[7+nv*NX]=1.0; mask[4]=1;}
#ifdef QZSDT
        else if (sys==SYS_QZS) {v[nv]-=x[8]; H[8+nv*NX]=1.0; mask[5]=1;}
#endif
        else mask[0]=1;

        vsat[i]=1; resp[i]=v[nv]; (*ns)++;
        
        /* variance of pseudorange error */
        var[nv]=vare[i]+vmeas+vion+vtrp;
        var[nv]+=varerr(opt,&obs[i],azel[1+i*2],sys,f1,nav);
        if (opt->robust&&rscale) {
            if (iter==3||iter==4) {
                double sc=igg3_var_scale(v[nv]/sqrt(MAX(var[nv],1e-4)),2.5,5.0);
                double next_sc=(sc>0.0&&sc<1e4)?sc:1e4;
                if (next_sc>rscale[i]) rscale[i]=next_sc;
            }
            if (iter>=3&&rscale[i]>1.0) {
                var[nv]*=rscale[i];
            }
        }
        nv++;
        trace(4,"sat=%2d azel=%5.1f %4.1f res=%7.3f sig=%5.3f\n",obs[i].sat,
              azel[i*2]*R2D,azel[1+i*2]*R2D,resp[i],sqrt(var[nv-1]));
    }
    /* constraint to avoid rank-deficient */
    for (i=0;i<NX-3;i++) {
        if (mask[i]) continue;
        v[nv]=0.0;
        for (j=0;j<NX;j++) H[j+nv*NX]=j==i+3?1.0:0.0;
        var[nv++]=0.01;
    }
    return nv;
}
/* validate solution ---------------------------------------------------------*/
static int valsol(const double *azel, const int *vsat, int n,
                  const prcopt_t *opt, const double *v, int nv, int nx,
                  char *msg)
{
    double azels[MAXOBS*2],dop[4],vv;
    int i,ns;
    
    trace(3,"valsol  : n=%d nv=%d\n",n,nv);
    
    /* Chi-square validation of residuals */
    vv=dot(v,v,nv);
    if (nv>nx&&vv>chisqr[nv-nx-1]) {
        sprintf(msg,"Warning: large chi-square error nv=%d vv=%.1f cs=%.1f",nv,vv,chisqr[nv-nx-1]);
        /* return 0; */ /* threshold too strict for all use cases, report error but continue on */
    }
    /* large GDOP check */
    for (i=ns=0;i<n;i++) {
        if (!vsat[i]) continue;
        azels[  ns*2]=azel[  i*2];
        azels[1+ns*2]=azel[1+i*2];
        ns++;
    }
    dops(ns,azels,opt->elmin,dop);
    if (dop[0]<=0.0||dop[0]>MAX_GDOP) {
        sprintf(msg,"gdop error nv=%d gdop=%.1f",nv,dop[0]);
        return 0;
    }
    return 1;
}
/* estimate receiver position ------------------------------------------------*/
static int estpos(const obsd_t *obs, int n, const double *rs, const double *dts,
                  const double *vare, const int *svh, const nav_t *nav,
                  const prcopt_t *opt, sol_t *sol, double *azel,
                  int *vsat, double *resp, char *msg)
{
    double x[NX]={0},dx[NX],Q[NX*NX],*v,*H,*var,sig,rscale[MAXOBS];
    int i,j,k,info,stat,nv,ns;
    
    trace(3,"estpos  : n=%d\n",n);
    
    v=mat(n+NX-3,1); H=mat(NX,n+NX-3); var=mat(n+NX-3,1);
    
    for (i=0;i<3;i++) x[i]=sol->rr[i];
    for (i=0;i<MAXOBS;i++) rscale[i]=1.0;

    for (i=0;i<MAXITR;i++) {

        /* pseudorange residuals (m) */
        nv=rescode(i,obs,n,rs,dts,vare,svh,nav,x,opt,v,H,var,azel,vsat,resp,
                   &ns,rscale);
        
        if (nv<NX) {
            sprintf(msg,"lack of valid sats ns=%d",nv);
            break;
        }
        /* weight by variance (lsq uses sqrt of weight */
        for (j=0;j<nv;j++) {
            sig=sqrt(var[j]);
            v[j]/=sig;
            for (k=0;k<NX;k++) H[k+j*NX]/=sig;
        }
        /* least square estimation */
        if ((info=lsq(H,v,NX,nv,dx,Q))) {
            sprintf(msg,"lsq error info=%d",info);
            break;
        }
        for (j=0;j<NX;j++) {
            x[j]+=dx[j];
        }
        if (norm(dx,NX)<1E-4) {
            sol->type=0;
            sol->time=timeadd(obs[0].time,-x[3]/CLIGHT);
            sol->dtr[0]=x[3]/CLIGHT; /* receiver clock bias (s) */
            sol->dtr[1]=x[4]/CLIGHT; /* GLO-GPS time offset (s) */
            sol->dtr[2]=x[5]/CLIGHT; /* GAL-GPS time offset (s) */
            sol->dtr[3]=x[6]/CLIGHT; /* BDS-GPS time offset (s) */
            sol->dtr[4]=x[7]/CLIGHT; /* IRN-GPS time offset (s) */
#ifdef QZSDT
            sol->dtr[5]=x[8]/CLIGHT; /* QZS-GPS time offset (s) */
#endif
            for (j=0;j<6;j++) sol->rr[j]=j<3?x[j]:0.0;
            for (j=0;j<3;j++) sol->qr[j]=(float)Q[j+j*NX];
            sol->qr[3]=(float)Q[1];    /* cov xy */
            sol->qr[4]=(float)Q[2+NX]; /* cov yz */
            sol->qr[5]=(float)Q[2];    /* cov zx */
            sol->ns=(uint8_t)ns;
            sol->age=sol->ratio=0.0;
            
            /* validate solution */
            if ((stat=valsol(azel,vsat,n,opt,v,nv,NX,msg))) {
                sol->stat=opt->sateph==EPHOPT_SBAS?SOLQ_SBAS:SOLQ_SINGLE;
            }
            free(v); free(H); free(var);
            return stat;
        }
    }
    if (i>=MAXITR) sprintf(msg,"iteration divergent i=%d",i);
    
    free(v); free(H); free(var);
    return 0;
}
/* RAIM FDE (failure detection and exclusion) -------------------------------*/
static int raim_fde(const obsd_t *obs, int n, const double *rs,
                    const double *dts, const double *vare, const int *svh,
                    const nav_t *nav, const prcopt_t *opt, const ssat_t *ssat, 
                    sol_t *sol, double *azel, int *vsat, double *resp, char *msg)
{
    obsd_t *obs_e;
    sol_t sol_e={{0}};
    char tstr[40],name[8],msg_e[128];
    double *rs_e,*dts_e,*vare_e,*azel_e,*resp_e,rms_e,rms=100.0;
    int i,j,k,nvsat,stat=0,*svh_e,*vsat_e,sat=0;
    
    trace(3,"raim_fde: %s n=%2d\n",time2str(obs[0].time,tstr,0),n);
    
    if (!(obs_e=(obsd_t *)malloc(sizeof(obsd_t)*n))) return 0;
    rs_e = mat(6,n); dts_e = mat(2,n); vare_e=mat(1,n); azel_e=zeros(2,n);
    svh_e=imat(1,n); vsat_e=imat(1,n); resp_e=mat(1,n); 
    
    for (i=0;i<n;i++) {
        
        /* satellite exclusion */
        for (j=k=0;j<n;j++) {
            if (j==i) continue;
            obs_e[k]=obs[j];
            matcpy(rs_e +6*k,rs +6*j,6,1);
            matcpy(dts_e+2*k,dts+2*j,2,1);
            vare_e[k]=vare[j];
            svh_e[k++]=svh[j];
        }
        /* estimate receiver position without a satellite */
        if (!estpos(obs_e,n-1,rs_e,dts_e,vare_e,svh_e,nav,opt,&sol_e,azel_e,
                    vsat_e,resp_e,msg_e)) {
            trace(3,"raim_fde: exsat=%2d (%s)\n",obs[i].sat,msg);
            continue;
        }
        for (j=nvsat=0,rms_e=0.0;j<n-1;j++) {
            if (!vsat_e[j]) continue;
            rms_e+=SQR(resp_e[j]);
            nvsat++;
        }
        if (nvsat<5) {
            trace(3,"raim_fde: exsat=%2d lack of satellites nvsat=%2d\n",
                  obs[i].sat,nvsat);
            continue;
        }
        rms_e=sqrt(rms_e/nvsat);
        
        trace(3,"raim_fde: exsat=%2d rms=%8.3f\n",obs[i].sat,rms_e);
        
        if (rms_e>rms) continue;
        
        /* save result */
        for (j=k=0;j<n;j++) {
            if (j==i) continue;
            matcpy(azel+2*j,azel_e+2*k,2,1);
            vsat[j]=vsat_e[k];
            resp[j]=resp_e[k++];
        }
        stat=1;
        sol_e.eventime = sol->eventime;
        *sol=sol_e;
        sat=obs[i].sat;
        rms=rms_e;
        vsat[i]=0;
        strcpy(msg,msg_e);
    }
#ifdef TRACE
    if (stat) {
        time2str(obs[0].time,tstr,2); satno2id(sat,name);
        trace(2,"%s: %s excluded by raim\n",tstr+11,name);
    }
#endif
    free(obs_e);
    free(rs_e ); free(dts_e ); free(vare_e); free(azel_e);
    free(svh_e); free(vsat_e); free(resp_e);
    return stat;
}
/* range rate residuals ------------------------------------------------------*/
static int resdop(const obsd_t *obs, int n, const double *rs, const double *dts,
                  const nav_t *nav, const double *rr, const double *x,
                  const double *azel, const int *vsat, double err, double *v,
                  double *H)
{
    double freq,rate,pos[3],E[9],a[3],e[3],vs[3],cosel,sig;
    int i,j,nv=0;
    
    trace(3,"resdop  : n=%d\n",n);
    
    ecef2pos(rr,pos); xyz2enu(pos,E);
    
    for (i=0;i<n&&i<MAXOBS;i++) {
        int f1=-1,k;
        for (k=0;k<NFREQ;k++) {
            if (obs[i].D[k]!=0.0&&sat2freq(obs[i].sat,obs[i].code[k],nav)>0.0) {
                f1=k; break;
            }
        }
        if (f1<0) continue;
        freq=sat2freq(obs[i].sat,obs[i].code[f1],nav);

        if (obs[i].D[f1]==0.0||freq==0.0||!vsat[i]||norm(rs+3+i*6,3)<=0.0) {
            continue;
        }
        /* LOS (line-of-sight) vector in ECEF */
        cosel=cos(azel[1+i*2]);
        a[0]=sin(azel[i*2])*cosel;
        a[1]=cos(azel[i*2])*cosel;
        a[2]=sin(azel[1+i*2]);
        matmul("TN",3,1,3,E,a,e);
        
        /* satellite velocity relative to receiver in ECEF */
        for (j=0;j<3;j++) {
            vs[j]=rs[j+3+i*6]-x[j];
        }
        /* range rate with earth rotation correction */
        rate=dot3(vs,e)+OMGE/CLIGHT*(rs[4+i*6]*rr[0]+rs[1+i*6]*x[0]-
                                     rs[3+i*6]*rr[1]-rs[  i*6]*x[1]);
        
        /* Std of range rate error (m/s) */
        sig=(err<=0.0)?1.0:err*CLIGHT/freq;
        
        /* range rate residual (m/s) */
        v[nv]=(-obs[i].D[f1]*CLIGHT/freq-(rate+x[3]-CLIGHT*dts[1+i*2]))/sig;
        
        /* design matrix */
        for (j=0;j<4;j++) {
            H[j+nv*4]=((j<3)?-e[j]:1.0)/sig;
        }
        nv++;
    }
    return nv;
}
/* estimate receiver velocity ------------------------------------------------*/
static void estvel(const obsd_t *obs, int n, const double *rs, const double *dts,
                   const nav_t *nav, const prcopt_t *opt, sol_t *sol,
                   const double *azel, const int *vsat)
{
    double x[4]={0},dx[4],Q[16],*v,*H;
    double err=opt->err[4]; /* Doppler error (Hz) */
    int i,j,nv;
    
    v=mat(n,1); H=mat(4,n);
    
    for (i=0;i<MAXITR;i++) {
        
        /* range rate residuals (m/s) */
        if ((nv=resdop(obs,n,rs,dts,nav,sol->rr,x,azel,vsat,err,v,H))<4) {
            break;
        }
        /* least square estimation */
        if (lsq(H,v,4,nv,dx,Q)) break;
        
        for (j=0;j<4;j++) x[j]+=dx[j];
        
        if (norm(dx,4)<1E-6) {
            trace(3,"estvel : vx=%.3f vy=%.3f vz=%.3f, n=%d\n",x[0],x[1],x[2],n);
            matcpy(sol->rr+3,x,3,1);
            sol->qv[0]=(float)Q[0];  /* xx */
            sol->qv[1]=(float)Q[5];  /* yy */
            sol->qv[2]=(float)Q[10]; /* zz */
            sol->qv[3]=(float)Q[1];  /* xy */
            sol->qv[4]=(float)Q[6];  /* yz */
            sol->qv[5]=(float)Q[2];  /* zx */
            break;
        }
    }
    free(v); free(H);
}
/* unified robust Step-1 helpers (wideband-first + soft quality + CMC + RANSAC/IGG-III) */
#define UNIFIED_CMC_WIN   15
#define UNIFIED_MIN_SNR   18.0
#define UNIFIED_WB_SNR    22.0

typedef struct {
    gtime_t t[UNIFIED_CMC_WIN];
    double val[UNIFIED_CMC_WIN];
    int head;
    int count;
    double mp_est;
} unified_cmc_slot_t;

typedef struct {
    unified_cmc_slot_t slot[MAXSAT][NFREQ];
} unified_cmc_t;

typedef struct {
    int idx;
    int sat;
    int sys;
    int clk_idx; /* clock state index in 3..NX-1 */
    int f1;
    int is_wb;
    double P;
    double rs[6];
    double dts;
    double vare;
    double vmeas;
    double snr;
    double pstd;
    uint8_t lli;
    double azel[2];
    double dion,vion,dtrp,vtrp;
    double sig0;
    double res;
} unified_meas_t;

static int cmp_dbl_asc(const void *a, const void *b)
{
    double da=*(const double *)a,db=*(const double *)b;
    return (da<db)?-1:(da>db?1:0);
}

static double median_dbl(double *arr, int n)
{
    if (n<=0) return 0.0;
    qsort(arr,(size_t)n,sizeof(double),cmp_dbl_asc);
    return (n%2)?arr[n/2]:0.5*(arr[n/2-1]+arr[n/2]);
}

/* update short-window Code-Minus-Carrier (CMC) multipath tracker */
static void unified_update_cmc(unified_cmc_t *ct, const obsd_t *obs, int n,
                               const nav_t *nav)
{
    int i,f,k;

    for (i=0;i<n;i++) {
        int sat=obs[i].sat;
        if (sat<=0||sat>MAXSAT) continue;
        for (f=0;f<NFREQ;f++) {
            unified_cmc_slot_t *cs=&ct->slot[sat-1][f];
            double freq,lam,cmc;
            int reset;

            if (obs[i].P[f]<=0.0||obs[i].L[f]==0.0||obs[i].code[f]==CODE_NONE) {
                cs->mp_est=-1.0;
                continue;
            }
            if ((freq=sat2freq(sat,obs[i].code[f],nav))<=0.0) continue;
            lam=CLIGHT/freq;
            cmc=obs[i].P[f]-lam*obs[i].L[f];

            reset=(obs[i].LLI[f]&LLI_SLIP)?1:0;
            if (!reset&&cs->count>0) {
                int last=(cs->head-1+UNIFIED_CMC_WIN)%UNIFIED_CMC_WIN;
                double dt=timediff(obs[i].time,cs->t[last]);
                if (dt<0.0||dt>5.0||fabs(cmc-cs->val[last])>25.0) {
                    reset=1;
                }
            }
            if (reset) {
                cs->head=0;
                cs->count=0;
            }
            cs->t[cs->head]=obs[i].time;
            cs->val[cs->head]=cmc;
            cs->head=(cs->head+1)%UNIFIED_CMC_WIN;
            if (cs->count<UNIFIED_CMC_WIN) cs->count++;

            if (cs->count>=3) {
                double tmp[UNIFIED_CMC_WIN],med,sum_sq=0.0,rms,jump;
                for (k=0;k<cs->count;k++) tmp[k]=cs->val[k];
                med=median_dbl(tmp,cs->count);
                for (k=0;k<cs->count;k++) {
                    double d=cs->val[k]-med;
                    sum_sq+=d*d;
                }
                rms=sqrt(sum_sq/cs->count);
                jump=fabs(cmc-med);
                cs->mp_est=MAX(rms,0.75*jump);
            }
            else {
                cs->mp_est=-1.0;
            }
        }
    }
}

/* return 1 if frequency slot/code corresponds to wideband signal */
static int unified_is_wb(int sys, int f, uint8_t code)
{
    if (sys==SYS_GPS||sys==SYS_QZS) return (f==2);
    if (sys==SYS_GAL) return (f==2||f==3||f==5);
    if (sys==SYS_CMP) return (f==2||f==3||code==CODE_L5X||code==CODE_L6I);
    return 0;
}

/* wideband-first primary code band selector (tree/wall safe) */
static int unified_select_band(const obsd_t *obs, const nav_t *nav,
                               const prcopt_t *opt)
{
    static const int order_wb[6]={2,3,5,0,4,1};
    int sys=satsys(obs->sat,NULL),k,best=-1;

    for (k=0;k<6;k++) {
        int f=order_wb[k];
        double snr;
        if (f>=opt->nf||f>=NFREQ) continue;
        if (obs->P[f]<=0.0||obs->code[f]==CODE_NONE) continue;
        if (sat2freq(obs->sat,obs->code[f],nav)<=0.0) continue;
        snr=(obs->SNR[f]>0.0)?obs->SNR[f]:38.0;
        if (snr<UNIFIED_MIN_SNR) continue;
        if (unified_is_wb(sys,f,obs->code[f])&&snr>=UNIFIED_WB_SNR) {
            return f;
        }
        if (best<0) best=f;
    }
    return best;
}

/* map constellation to state vector index (3..NX-1) */
static int unified_clk_idx(int sys)
{
    switch (sys) {
        case SYS_GPS: return 3;
        case SYS_GLO: return 4;
        case SYS_GAL: return 5;
        case SYS_CMP: return 6;
        case SYS_IRN: return 7;
#ifdef QZSDT
        case SYS_QZS: return 8;
#endif
        default: return -1;
    }
}

/* compute continuous soft variance combining band, el, SNR, Pstd, LLI, CMC, and optional nav_sig */
static double unified_soft_var(const unified_meas_t *m, const nav_t *nav,
                               const unified_cmc_t *ct, gtime_t tobs)
{
    double el=(m->azel[1]<MIN_EL)?MIN_EL:m->azel[1];
    double sin_el=sin(el);
    double band_sig=m->is_wb?0.85:(m->sys==SYS_GLO?2.6:1.8);
    double var=m->vare+m->vmeas+m->vion+m->vtrp+SQR(band_sig/sin_el);
    double snr=(m->snr>0.0)?m->snr:38.0;
    double snr_def=MAX(45.0-snr,0.0);

    var+=SQR(0.35)*pow(10.0,0.1*snr_def);
    if (m->pstd>0.0) var+=SQR(1.5*m->pstd);
    if (m->lli&(LLI_SLIP|LLI_HALFC)) var*=3.0;

    if (ct) {
        const unified_cmc_slot_t *cs=&ct->slot[m->sat-1][m->f1];
        if (cs->mp_est>=0.0) {
            var+=SQR(2.0*cs->mp_est);
            if (cs->mp_est>2.0) {
                double ex=cs->mp_est/2.0;
                var*=(1.0+SQR(ex));
            }
        }
        else {
            var*=2.0;
        }
    }
    if (nav&&nav->nav_sig.time.time>0&&
        fabs(timediff(tobs,nav->nav_sig.time))<=5.0&&
        nav->nav_sig.valid[m->sat-1]) {
        double r_ratio=fabs((double)nav->nav_sig.pr_res[m->sat-1])/2.5;
        double mult=1.0+SQR(r_ratio);
        if (nav->nav_sig.qual[m->sat-1]<5||!nav->nav_sig.pr_used[m->sat-1]) {
            mult*=3.0;
        }
        if (mult>200.0) mult=200.0;
        var*=mult;
    }
    return var;
}

/* score candidate 3D position using per-constellation median clocks + truncated loss */
static double unified_score_pos(const double *rr, const unified_meas_t *ms,
                                int nm, double *clk_out)
{
    double raw_clk[NX-3][MAXOBS],cval[MAXOBS],med_clk[NX-3]={0},loss=0.0;
    int n_clk[NX-3]={0},i,s;
    const double cap=2.5;

    for (i=0;i<nm;i++) {
        double e[3],r=geodist(ms[i].rs,rr,e);
        int cs=ms[i].clk_idx-3;
        if (r<=0.0||cs<0||cs>=NX-3) return 1e18;
        cval[i]=ms[i].P-(r-CLIGHT*ms[i].dts+ms[i].dion+ms[i].dtrp);
        raw_clk[cs][n_clk[cs]++]=cval[i];
    }
    for (s=0;s<NX-3;s++) {
        if (n_clk[s]>0) med_clk[s]=median_dbl(raw_clk[s],n_clk[s]);
        if (clk_out) clk_out[s]=med_clk[s];
    }
    for (i=0;i<nm;i++) {
        double v=cval[i]-med_clk[ms[i].clk_idx-3];
        double u=fabs(v)/MAX(ms[i].sig0,0.8);
        loss+=(u<cap)?SQR(u):SQR(cap);
    }
    return loss;
}

/* solve weighted LSQ over active measurements (w_extra[i] > 0) */
static int unified_solve_wlsq(const unified_meas_t *ms, int nm,
                              const double *w_extra, double *x,
                              double *Q_out, int max_iter)
{
    double *H,*v,dx[NX],Q[NX*NX];
    int iter,i,j,ok=0;

    H=mat(NX,nm+NX-3);
    v=mat(nm+NX-3,1);
    for (iter=0;iter<max_iter;iter++) {
        int mask[NX-3]={0},nv=0,n_active=0;
        for (i=0;i<nm;i++) {
            double we=w_extra?w_extra[i]:1.0,e[3],r,sig,res;
            if (we<=1e-6) continue;
            if ((r=geodist(ms[i].rs,x,e))<=0.0) continue;
            sig=ms[i].sig0/sqrt(we);
            res=ms[i].P-(r+x[ms[i].clk_idx]-CLIGHT*ms[i].dts+
                         ms[i].dion+ms[i].dtrp);
            v[nv]=res/sig;
            for (j=0;j<NX;j++) H[j+nv*NX]=0.0;
            H[0+nv*NX]=-e[0]/sig;
            H[1+nv*NX]=-e[1]/sig;
            H[2+nv*NX]=-e[2]/sig;
            H[ms[i].clk_idx+nv*NX]=1.0/sig;
            mask[ms[i].clk_idx-3]=1;
            nv++;
        }
        for (i=0;i<NX-3;i++) {
            if (mask[i]) {
                n_active++;
            }
            else {
                v[nv]=0.0;
                for (j=0;j<NX;j++) H[j+nv*NX]=0.0;
                H[(3+i)+nv*NX]=10.0;
                nv++;
            }
        }
        if (nv<NX||n_active==0) {
            ok=0;
            break;
        }
        if (lsq(H,v,NX,nv,dx,Q)!=0) {
            ok=0;
            break;
        }
        for (j=0;j<NX;j++) x[j]+=dx[j];
        ok=1;
        if (norm(dx,NX)<1e-3) break;
    }
    if (ok&&Q_out) memcpy(Q_out,Q,sizeof(Q));
    free(H); free(v);
    return ok;
}

/* unified Step-1 solver for wall multipath and tree canopy */
static int unified_estpos(const obsd_t *obs, int n, const double *rs,
                          const double *dts, const double *vare,
                          const int *svh, const nav_t *nav,
                          const prcopt_t *opt, sol_t *sol, double *azel,
                          int *vsat, double *resp, char *msg)
{
    static unified_cmc_t cmc_ctx[2];
    static const int top_ks[4]={8,12,16,20};
    unified_cmc_t *ct=&cmc_ctx[(obs[0].rcv==2)?1:0];
    unified_meas_t ms[MAXOBS];
    double x_seed[NX]={0},pos_seed[3],best_x[NX]={0},best_loss,x_try[NX];
    double w_irls[MAXOBS],x[NX],Q[NX*NX]={0};
    int order[MAXOBS],nm=0,i,j,k,tk,trial,ir,ns_eff=0,week=0;
    double itow_s;

    /* seed rough 3D geometry via stock estpos() when uninitialized */
    if (!estpos(obs,n,rs,dts,vare,svh,nav,opt,sol,azel,vsat,resp,msg)||
        norm(sol->rr,3)<RE_WGS84/2.0) {
        if (norm(sol->rr,3)<RE_WGS84/2.0) return 0;
    }
    memcpy(x_seed,sol->rr,3*sizeof(double));
    ecef2pos(x_seed,pos_seed);

    unified_update_cmc(ct,obs,n,nav);
    itow_s=time2gpst(obs[0].time,&week);

    for (i=0;i<n&&nm<MAXOBS;i++) {
        int sat=obs[i].sat,sys=satsys(sat,NULL),cidx=unified_clk_idx(sys),f1;
        double e[3],az[2],r,P,vmeas=0.0,freq,dion=0.0,vion=0.0,dtrp=0.0,vtrp=0.0;
        unified_meas_t *m;

        if (cidx<0||!(sys&opt->navsys)) continue;
        if (satexclude(sat,vare[i],svh[i],opt)) continue;
        if (opt->osnma_mode==2&&sys==SYS_GAL&&
            (nav->osnma_auth[sat-1]==AUTH_FAILED||
             nav->osnma_auth[sat-1]==AUTH_SPOOFED)) continue;
        if (norm(rs+i*6,3)<RE_WGS84/2.0) continue;
        if ((r=geodist(rs+i*6,x_seed,e))<=0.0) continue;
        if (satazel(pos_seed,e,az)<opt->elmin) continue;
        if ((f1=unified_select_band(&obs[i],nav,opt))<0) continue;
        if ((P=prange_single(&obs[i],nav,opt,f1,&vmeas))<=0.0) continue;
        if ((freq=sat2freq(sat,obs[i].code[f1],nav))<=0.0) continue;
        if (!ionocorr(obs[0].time,nav,sat,pos_seed,az,opt->ionoopt,&dion,&vion)) continue;
        dion*=SQR(FREQL1/freq);
        vion*=SQR(SQR(FREQL1/freq));
        if (!tropcorr(obs[0].time,nav,pos_seed,az,opt->tropopt,&dtrp,&vtrp)) continue;

        m=&ms[nm++];
        m->idx=i; m->sat=sat; m->sys=sys; m->clk_idx=cidx; m->f1=f1;
        m->is_wb=unified_is_wb(sys,f1,obs[i].code[f1]);
        m->P=P;
        memcpy(m->rs,rs+i*6,6*sizeof(double));
        m->dts=dts[i*2]; m->vare=vare[i]; m->vmeas=vmeas;
        m->snr=obs[i].SNR[f1]; m->pstd=obs[i].Pstd[f1]; m->lli=obs[i].LLI[f1];
        m->azel[0]=az[0]; m->azel[1]=az[1];
        m->dion=dion; m->vion=vion; m->dtrp=dtrp; m->vtrp=vtrp;
        m->sig0=sqrt(unified_soft_var(m,nav,ct,obs[0].time));
        m->res=0.0;
    }
    if (nm<5) return 0;

    /* Stage A: consensus seed via clean subsets + deterministic RANSAC */
    memcpy(best_x,x_seed,3*sizeof(double));
    best_loss=unified_score_pos(best_x,ms,nm,best_x+3);

    for (i=0;i<nm;i++) order[i]=i;
    for (i=0;i<nm;i++) {
        for (j=i+1;j<nm;j++) {
            if (ms[order[j]].sig0<ms[order[i]].sig0) {
                int tmp=order[i]; order[i]=order[j]; order[j]=tmp;
            }
        }
    }

    memcpy(x_try,best_x,sizeof(x_try));
    if (unified_solve_wlsq(ms,nm,NULL,x_try,NULL,6)) {
        double clk_tmp[NX-3],loss=unified_score_pos(x_try,ms,nm,clk_tmp);
        if (loss<best_loss) {
            best_loss=loss;
            memcpy(best_x,x_try,3*sizeof(double));
            memcpy(best_x+3,clk_tmp,sizeof(clk_tmp));
        }
    }
    for (tk=0;tk<4;tk++) {
        int K=top_ks[tk];
        double w_sub[MAXOBS]={0};
        if (K>=nm) continue;
        for (i=0;i<K;i++) w_sub[order[i]]=1.0;
        memcpy(x_try,x_seed,3*sizeof(double));
        memset(x_try+3,0,(NX-3)*sizeof(double));
        if (unified_solve_wlsq(ms,nm,w_sub,x_try,NULL,6)&&
            norm(x_try,3)>6.0e6&&norm(x_try,3)<6.8e6) {
            double clk_tmp[NX-3],loss=unified_score_pos(x_try,ms,nm,clk_tmp);
            if (loss<best_loss) {
                best_loss=loss;
                memcpy(best_x,x_try,3*sizeof(double));
                memcpy(best_x+3,clk_tmp,sizeof(clk_tmp));
            }
        }
    }
    {
        uint32_t rng=(uint32_t)(itow_s*10.0)^0x9E3779B9u;
        int pool=(nm*3)/4;
        if (pool<8) pool=nm;
        for (trial=0;trial<48;trial++) {
            double w_sub[MAXOBS]={0};
            int picked=0,tries=0,target=(pool>=10)?8:pool;
            while (picked<target&&tries<64) {
                int idx;
                rng=rng*1664525u+1013904223u;
                idx=order[(rng>>8)%(uint32_t)pool];
                if (w_sub[idx]==0.0) {
                    w_sub[idx]=1.0;
                    picked++;
                }
                tries++;
            }
            memcpy(x_try,x_seed,3*sizeof(double));
            memset(x_try+3,0,(NX-3)*sizeof(double));
            if (unified_solve_wlsq(ms,nm,w_sub,x_try,NULL,5)&&
                norm(x_try,3)>6.0e6&&norm(x_try,3)<6.8e6) {
                double clk_tmp[NX-3],loss=unified_score_pos(x_try,ms,nm,clk_tmp);
                if (loss<best_loss) {
                    best_loss=loss;
                    memcpy(best_x,x_try,3*sizeof(double));
                    memcpy(best_x+3,clk_tmp,sizeof(clk_tmp));
                }
            }
        }
    }

    /* Stage B: fresh MAD-scaled IGG-III IRLS with PDOP guard */
    memcpy(x,best_x,sizeof(x));
    for (i=0;i<nm;i++) w_irls[i]=1.0;
    for (ir=0;ir<8;ir++) {
        double abs_u[MAXOBS],mad,rob_scale,azels[MAXOBS*2],dop[4]={0},x_prev[3],step;
        int n_good=0;

        for (i=0;i<nm;i++) {
            double e[3],r=geodist(ms[i].rs,x,e);
            ms[i].res=ms[i].P-(r+x[ms[i].clk_idx]-CLIGHT*ms[i].dts+
                               ms[i].dion+ms[i].dtrp);
            abs_u[i]=fabs(ms[i].res)/MAX(ms[i].sig0,0.8);
        }
        mad=median_dbl(abs_u,nm);
        rob_scale=1.4826*mad;
        if (rob_scale<1.0) rob_scale=1.0;
        if (rob_scale>4.0) rob_scale=4.0;

        for (i=0;i<nm;i++) {
            double u=fabs(ms[i].res)/(MAX(ms[i].sig0,0.8)*rob_scale);
            double w=igg3_weight(u,1.5,3.5);
            if (w<1e-4) w=1e-4;
            w_irls[i]=w;
            if (w>0.15) {
                azels[n_good*2]=ms[i].azel[0];
                azels[n_good*2+1]=ms[i].azel[1];
                n_good++;
            }
        }
        dops(n_good,azels,opt->elmin,dop);
        if (n_good<8||dop[1]<=0.0||dop[1]>4.5) {
            for (i=0;i<nm;i++) {
                double u=fabs(ms[i].res)/(MAX(ms[i].sig0,0.8)*rob_scale);
                double w=igg3_weight(u,2.5,6.0);
                if (w<0.02) w=0.02;
                w_irls[i]=w;
            }
        }
        memcpy(x_prev,x,3*sizeof(double));
        if (!unified_solve_wlsq(ms,nm,w_irls,x,Q,3)) break;
        step=sqrt(SQR(x[0]-x_prev[0])+SQR(x[1]-x_prev[1])+SQR(x[2]-x_prev[2]));
        if (step<1e-3&&ir>=2) break;
    }

    if (norm(x,3)<RE_WGS84/2.0) return 0;

    for (i=0;i<n;i++) {
        vsat[i]=0;
        resp[i]=0.0;
    }
    for (i=0;i<nm;i++) {
        k=ms[i].idx;
        azel[k*2]=ms[i].azel[0];
        azel[1+k*2]=ms[i].azel[1];
        resp[k]=ms[i].res;
        if (w_irls[i]>0.15) {
            vsat[k]=1;
            ns_eff++;
        }
    }
    if (ns_eff<4) return 0;

    sol->type=0;
    sol->time=timeadd(obs[0].time,-x[3]/CLIGHT);
    for (j=0;j<NX-3&&j<6;j++) sol->dtr[j]=x[3+j]/CLIGHT;
    for (j=0;j<6;j++) sol->rr[j]=j<3?x[j]:0.0;
    for (j=0;j<3;j++) sol->qr[j]=(float)Q[j+j*NX];
    sol->qr[3]=(float)Q[1];
    sol->qr[4]=(float)Q[2+NX];
    sol->qr[5]=(float)Q[2];
    sol->ns=(uint8_t)ns_eff;
    sol->age=sol->ratio=0.0;
    sol->stat=opt->sateph==EPHOPT_SBAS?SOLQ_SBAS:SOLQ_SINGLE;
    msg[0]='\0';
    return 1;
}
/* single-point positioning ----------------------------------------------------
* compute receiver position, velocity, clock bias by single-point positioning
* with pseudorange and doppler observables
* args   : obsd_t *obs      I   observation data
*          int    n         I   number of observation data
*          nav_t  *nav      I   navigation data
*          prcopt_t *opt    I   processing options
*          sol_t  *sol      IO  solution
*          double *azel     IO  azimuth/elevation angle (rad) (NULL: no output)
*          ssat_t *ssat     IO  satellite status              (NULL: no output)
*          char   *msg      O   error message for error exit
* return : status(1:ok,0:error)
*-----------------------------------------------------------------------------*/
extern int pntpos(const obsd_t *obs, int n, const nav_t *nav,
                  const prcopt_t *opt, sol_t *sol, double *azel, ssat_t *ssat,
                  char *msg)
{
    prcopt_t opt_=*opt;
    double *rs,*dts,*var,*azel_,*resp;
    int i,stat,vsat[MAXOBS]={0},svh[MAXOBS];
    
    char tstr[40];
    trace(3,"pntpos  : tobs=%s n=%d\n",time2str(obs[0].time,tstr,3),n);
    
    sol->stat=SOLQ_NONE;
    
    if (n<=0) {
        strcpy(msg,"no observation data");
        return 0;
    }
    sol->time=obs[0].time;
    msg[0]='\0';
    sol->eventime = obs[0].eventime;
    
    rs=mat(6,n); dts=mat(2,n); var=mat(1,n); azel_=zeros(2,n); resp=mat(1,n);
    
    if (ssat) {
        for (i=0;i<MAXSAT;i++) {
            ssat[i].snr_rover[0]=0;
            ssat[i].snr_base[0]=0;
        }
        for (i=0;i<n;i++)
            ssat[obs[i].sat-1].snr_rover[0]=obs[i].SNR[0];
    }
    
    if (opt_.mode!=PMODE_SINGLE) { /* for precise positioning */
        opt_.ionoopt=IONOOPT_BRDC;
        opt_.tropopt=TROPOPT_SAAS;
    }
    if (opt_.sateph==EPHOPT_SSRAPC||opt_.sateph==EPHOPT_SSRCOM) {
        satpos_ssr_set_coast(opt_.ssr_coast,opt_.ssr_coast_max);
    }
    /* satellite positions, velocities and clocks */
    satposs(sol->time,obs,n,nav,opt_.sateph,rs,dts,var,svh);
    if ((opt_.sateph==EPHOPT_SSRAPC||opt_.sateph==EPHOPT_SSRCOM)&&opt_.hybrid_ppp) {
        for (i=0;i<n;i++) {
            if (svh[i]<0||norm(rs+i*6,3)<RE_WGS84/2.0) {
                satposs(sol->time,obs+i,1,nav,EPHOPT_BRDC,
                        rs+i*6,dts+i*2,var+i,svh+i);
                if (svh[i]>=0&&norm(rs+i*6,3)>RE_WGS84/2.0) {
                    var[i]+=SQR(1.5); /* downweight BRDC fallback vs SSR sats */
                }
            }
        }
    }
    
    /* estimate receiver position and time with pseudorange */
    if (opt_.robust&&opt_.ionoopt!=IONOOPT_IFLC&&!opt_.l5_only) {
        stat=unified_estpos(obs,n,rs,dts,var,svh,nav,&opt_,sol,azel_,vsat,resp,msg);
        if (!stat) {
            stat=estpos(obs,n,rs,dts,var,svh,nav,&opt_,sol,azel_,vsat,resp,msg);
        }
    }
    else {
        stat=estpos(obs,n,rs,dts,var,svh,nav,&opt_,sol,azel_,vsat,resp,msg);
    }
    
    /* RAIM FDE */
    if (!stat&&n>=6&&opt->posopt[4]) {
        stat=raim_fde(obs,n,rs,dts,var,svh,nav,&opt_,ssat,sol,azel_,vsat,resp,msg);
    }
    /* estimate receiver velocity with Doppler */
    if (stat) {
        estvel(obs,n,rs,dts,nav,&opt_,sol,azel_,vsat);
    }
    if (azel) {
        for (i=0;i<n*2;i++) azel[i]=azel_[i];
    }
    if (ssat) {
        for (i=0;i<MAXSAT;i++) {
            ssat[i].vs=0;
            ssat[i].azel[0]=ssat[i].azel[1]=0.0;
            ssat[i].resp[0]=ssat[i].resc[0]=0.0;
        }
        for (i=0;i<n;i++) {
            ssat[obs[i].sat-1].azel[0]=azel_[  i*2];
            ssat[obs[i].sat-1].azel[1]=azel_[1+i*2];
            if (!vsat[i]) continue;
            ssat[obs[i].sat-1].vs=1;
            ssat[obs[i].sat-1].resp[0]=resp[i];
        }
    }
    free(rs); free(dts); free(var); free(azel_); free(resp);
    return stat;
}
