/*------------------------------------------------------------------------------
* rtklib unit test driver : ppp functions
*-----------------------------------------------------------------------------*/
#include <stdio.h>
#include <math.h>
#include <assert.h>
#include "../../src/rtklib.h"
#define SQR(x) ((x)*(x))

/* eci2ecef() */
void utest1(void)
{
    double ep1[]={1999,3,4,0,0,0};
    double gmst,U[9];
    double U1[]={
        -0.947378027425279,        0.320116956820115,   -8.43090456427539e-005,
         -0.32011695222455,       -0.947378030590727,   -6.36592598714651e-005,
      -0.00010025094616549,   -3.33206293083182e-005,        0.999999994419742
    };
    double erpv[5]={0.06740*D2R/3600,0.24713*D2R/3600,0.649232};
    int i,j;
    
    eci2ecef(epoch2time(ep1),erpv,U,&gmst);
    
    for (i=0;i<3;i++) for (j=0;j<3;j++) {
        printf("U(%d,%d)=%15.12f %15.12f %15.12f\n",i,j,
               U[i+j*3],U1[j+i*3],U[i+j*3]-U1[j+i*3]);
        assert(fabs(U[i+j*3]-U1[j+i*3])<1E-11);
    }
    printf("%s utset1 : OK\n",__FILE__);
}
/* sunmoonpos() */
void utest2(void)
{
    double ep1[]={2010,12,31,8,9,10}; /* utc */
    double rs[]={70842740307.0837,115293403265.153,-57704700666.9715}; /* de405 */
    double rm[]={350588081.147922,29854134.6432052,-136870369.169738};
    double rsun[3],rmoon[3],erpv[5]={0};
    int i;
    
    sunmoonpos(epoch2time(ep1),erpv,rsun,rmoon,NULL);
    printf("X_sun =%15.0f %15.0f %7.4f\n",rsun [0],rs[0],(rsun [0]-rs[0])/rsun [0]);
    printf("Y_sun =%15.0f %15.0f %7.4f\n",rsun [1],rs[1],(rsun [1]-rs[1])/rsun [1]);
    printf("Z_sun =%15.0f %15.0f %7.4f\n",rsun [2],rs[2],(rsun [2]-rs[2])/rsun [2]);
    printf("X_moon=%15.0f %15.0f %7.4f\n",rmoon[0],rm[0],(rmoon[0]-rm[0])/rmoon[0]);
    printf("Y_moon=%15.0f %15.0f %7.4f\n",rmoon[1],rm[1],(rmoon[1]-rm[1])/rmoon[1]);
    printf("Z_moon=%15.0f %15.0f %7.4f\n",rmoon[2],rm[2],(rmoon[2]-rm[2])/rmoon[2]);
    
    for (i=0;i<3;i++) {
        assert(fabs((rsun [i]-rs[i])/rsun [i])<0.03);
        assert(fabs((rmoon[i]-rm[i])/rmoon[i])<0.03);
    }
    printf("%s utset2 : OK\n",__FILE__);
}
/* tidedisp() */
void utest3(void)
{
    double ep1[]={2010,6,7,1,2,3};
    double rr[]={-3957198.431,3310198.621,3737713.474}; /* TSKB */
    double dp[]={-0.05294,0.075607,0.03644};
    double dr[3]={0};
    int i;
    
    tidedisp(epoch2time(ep1),rr,1,NULL,NULL,dr);
    
    printf("X_disp=%8.5f %8.5f %8.5f\n",dr[0],dp[0],dr[0]-dp[0]);
    printf("Y_disp=%8.5f %8.5f %8.5f\n",dr[1],dp[1],dr[1]-dp[1]);
    printf("Z_disp=%8.5f %8.5f %8.5f\n",dr[2],dp[2],dr[2]-dp[2]);
    
    for (i=0;i<3;i++) {
        assert(fabs(dr[i]-dp[i])<0.0015);
    }
    printf("%s utset3 : OK\n",__FILE__);
}
/* pppnx() multi-band per-constellation IFB state count */
void utest4(void)
{
    prcopt_t opt=prcopt_default;
    int nx_iflc,nx_est3,nx_est6;

    opt.dynamics=0;
    opt.tropopt=TROPOPT_EST;

    opt.ionoopt=IONOOPT_IFLC;
    opt.nf=6;
    nx_iflc=pppnx(&opt);
    assert(nx_iflc==3+NSYS+1+MAXSAT);

    opt.ionoopt=IONOOPT_EST;
    opt.nf=3;
    nx_est3=pppnx(&opt);
    assert(nx_est3==3+NSYS+1+MAXSAT+NSYS*3+3*MAXSAT);

    opt.nf=6;
    nx_est6=pppnx(&opt);
    assert(nx_est6==3+NSYS+1+MAXSAT+NSYS*6+6*MAXSAT);

    printf("%s utest4 : OK\n",__FILE__);
}
/* ppp_ar() EWL/WL/NL & pbias gating */
void utest5(void)
{
    prcopt_t opt=prcopt_default;
    rtk_t rtk;
    nav_t nav;
    obsd_t obs[6];
    double azel[12];
    int exc[6]={0};
    double *xp,*Pp;
    gtime_t t0=epoch2time((double[]){2026,12,3,12,0,0});
    int i,f,nr,ret,sats[6]={1,2,3,4,5,6};
    /* true integer SD ambiguities on f0, f1, f2 relative to sat 1 */
    double true_n0[6]={0,  3, -2,  5, -1,  4};
    double true_n1[6]={0, -1,  4, -3,  2,  1};
    double true_n2[6]={0,  2, -3,  1, -2,  3};
    double lams[3]={CLIGHT/FREQL1,CLIGHT/FREQL2,CLIGHT/FREQL5};
    uint8_t codes[3]={CODE_L1C,CODE_L2X,CODE_L5X};
    double rcv_b[3]={12.345, -7.891, 4.567};

    memset(&nav,0,sizeof(nav));
    memset(obs,0,sizeof(obs));
    opt.mode=PMODE_PPP_STATIC;
    opt.dynamics=0;
    opt.ionoopt=IONOOPT_EST;
    opt.tropopt=TROPOPT_EST;
    opt.nf=3;
    opt.modear=ARMODE_CONT;
    opt.minlock=5;
    opt.elmin=10.0*D2R;
    opt.elmaskar=10.0*D2R;
    opt.thresar[0]=3.0;
    opt.sateph=EPHOPT_SSRAPC;

    nr=pppnx(&opt)-opt.nf*MAXSAT;
    memset(&rtk,0,sizeof(rtk));
    rtk.opt=opt;
    rtk.nx=rtk.na=pppnx(&opt);
    rtk.x=zeros(rtk.nx,1);
    rtk.P=zeros(rtk.nx,rtk.nx);
    rtk.xa=zeros(rtk.na,1);
    rtk.Pa=zeros(rtk.na,rtk.na);
    xp=mat(rtk.nx,1);
    Pp=mat(rtk.nx,rtk.nx);

    for (i=0;i<6;i++) {
        obs[i].time=t0;
        obs[i].sat=sats[i];
        obs[i].rcv=1;
        azel[0+i*2]=i*0.5;
        azel[1+i*2]=(25.0+i*10.0)*D2R;
        rtk.ssat[sats[i]-1].vs=1;
        for (f=0;f<3;f++) {
            obs[i].code[f]=codes[f];
            obs[i].L[f]=1000.0;
            obs[i].P[f]=2E7;
            rtk.ssat[sats[i]-1].vsat[f]=1;
            rtk.ssat[sats[i]-1].lock[f]=20;
        }
    }
    for (i=0;i<rtk.nx;i++) rtk.P[i+i*rtk.nx]=1.0;
    for (i=0;i<6;i++) {
        int s=sats[i]-1;
        double n_arr[3]={true_n0[i],true_n1[i],true_n2[i]};
        for (f=0;f<3;f++) {
            int idx=nr+MAXSAT*f+s;
            /* small float perturbation within 0.08 cyc */
            double pert=(f==0?0.05:-0.04)*(i%2==0?1.0:-1.0);
            rtk.x[idx]=rcv_b[f]+(n_arr[f]+pert)*lams[f];
            rtk.P[idx+idx*rtk.nx]=SQR(0.08*lams[f]);
        }
    }

    /* 1) Without pbias (t0[5].time==0), default ppp_ar must return 0 */
    matcpy(xp,rtk.x,rtk.nx,1);
    matcpy(Pp,rtk.P,rtk.nx,rtk.nx);
    ret=ppp_ar(&rtk,obs,6,exc,&nav,azel,xp,Pp);
    assert(ret==0);

    /* 2) With -AR_NOPBIAS, best-effort EWL/WL/NL resolves cleanly */
    strcpy(rtk.opt.pppopt,"-AR_NOPBIAS");
    matcpy(xp,rtk.x,rtk.nx,1);
    matcpy(Pp,rtk.P,rtk.nx,rtk.nx);
    ret=ppp_ar(&rtk,obs,6,exc,&nav,azel,xp,Pp);
    assert(ret==1);
    assert(rtk.ssat[sats[1]-1].fix[0]==2);

    /* 3) Without -AR_NOPBIAS, valid SSR pbias enables full AR */
    rtk.opt.pppopt[0]='\0';
    for (i=0;i<6;i++) {
        rtk.ssat[sats[i]-1].fix[0]=0;
        nav.ssr[sats[i]-1].t0[5]=t0;
    }
    matcpy(xp,rtk.x,rtk.nx,1);
    matcpy(Pp,rtk.P,rtk.nx,rtk.nx);
    ret=ppp_ar(&rtk,obs,6,exc,&nav,azel,xp,Pp);
    assert(ret==1);
    assert(rtk.sol.ratio>=3.0f);
    for (i=1;i<6;i++) {
        double sd_n0=(xp[nr+sats[i]-1]-xp[nr+sats[0]-1])/lams[0];
        assert(fabs(sd_n0-true_n0[i])<1E-3);
        assert(rtk.ssat[sats[i]-1].fix[0]==2);
    }

    free(xp); free(Pp);
    free(rtk.x); free(rtk.P); free(rtk.xa); free(rtk.Pa);
    printf("%s utest5 : OK\n",__FILE__);
}
/* init_iono_prior via ionvtec() and sbsioncorr() in udiono_ppp() */
void utest6(void)
{
    prcopt_t opt=prcopt_default;
    rtk_t rtk;
    nav_t nav;
    obsd_t obs[1];
    gtime_t t0=epoch2time((double[]){2026,12,3,12,0,0});
    double pos[3]={47.19*D2R,8.48*D2R,476.0};
    double dion_exp=0.0,var_exp=0.0,mf;
    int j_ion;

    memset(&nav,0,sizeof(nav));
    memset(obs,0,sizeof(obs));
    opt.mode=PMODE_PPP_STATIC;
    opt.dynamics=0;
    opt.ionoopt=IONOOPT_EST;
    opt.tropopt=TROPOPT_EST;
    opt.nf=3;

    memset(&rtk,0,sizeof(rtk));
    rtk.opt=opt;
    rtk.nx=rtk.na=pppnx(&opt);
    rtk.x=zeros(rtk.nx,1);
    rtk.P=zeros(rtk.nx,rtk.nx);
    rtk.xa=zeros(rtk.na,1);
    rtk.Pa=zeros(rtk.na,rtk.na);
    pos2ecef(pos,rtk.sol.rr);
    rtk.sol.time=t0;

    obs[0].time=t0;
    obs[0].sat=1;
    obs[0].rcv=1;
    obs[0].code[0]=CODE_L1C;
    obs[0].P[0]=2.1E7;
    obs[0].L[0]=1.1E8;
    rtk.ssat[0].vs=1;
    rtk.ssat[0].azel[0]=180.0*D2R;
    rtk.ssat[0].azel[1]=45.0*D2R;

    /* Populate synthetic SSR VTEC layer (constant 20 TECU -> cosC[0][0][0]=20) */
    nav.vtec.nlay=1;
    nav.vtec.hgt[0]=450.0;
    nav.vtec.nmax[0]=1;
    nav.vtec.mmax[0]=1;
    nav.vtec.qi=1.0;
    nav.vtec.cosC[0][0][0]=20.0;

    assert(ionvtec(t0,&nav,pos,rtk.ssat[0].azel,FREQL1,&dion_exp,&var_exp)==1);
    mf=ionmapf(pos,rtk.ssat[0].azel);

    /* Call pppos() on single-freq sat (no L2/L5 pseudorange!) -> must init iono from ionvtec() */
    pppos(&rtk,obs,1,&nav);
    j_ion=3+NSYS+1+0; /* II(1, &opt) */
    assert(rtk.x[j_ion]>0.5);
    assert(fabs(rtk.x[j_ion]-dion_exp/mf)<0.5);
    assert(rtk.P[j_ion+j_ion*rtk.nx]<150.0);

    free(rtk.x); free(rtk.P); free(rtk.xa); free(rtk.Pa);
    printf("%s utest6 : OK\n",__FILE__);
}
int main(void)
{
    utest1();
    utest2();
    utest3();
    utest4();
    utest5();
    utest6();
    return 0;
}
