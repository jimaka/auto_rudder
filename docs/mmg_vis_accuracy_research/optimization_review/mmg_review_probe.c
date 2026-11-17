#include <stdio.h>
#include "mmg_plant.h"
int main(void) {
  mmg_params_t p; mmg_plant_t a; double x,y,n,j,kt,xp,K,T;
  mmg_params_kvlcc2(&p);
  mmg_nomoto_equivalent(&p,p.u0,&K,&T);
  printf("KVLCC2 bridge K=%.9g T=%.9g\n",K,T);
  mmg_params_kvlcc2_fast(&p); mmg_nomoto_equivalent(&p,p.u0,&K,&T);
  printf("fast bridge K=%.9g T=%.9g\n",K,T);
  mmg_params_kvlcc2(&p);
  for(int i=0;i<2;i++) {
    double u=i?1e-9:0.0;
    mmg_prop_(&p,u,p.wP0,p.nps0,&xp,&j,&kt);
    mmg_rudder_forces_(&p,u,u,p.wP0,0,0,j,kt,p.nps0,0.1,&x,&y,&n);
    printf("u=%.3g J=%.9g rudder_N=%.9g\n",u,j,n);
  }
  p.Yv=NAN; printf("NaN Yv validate=%d\n",mmg_params_validate(&p));
  mmg_params_kvlcc2(&p); p.Lpp=-1;
  mmg_plant_init(&a,&p,p.u0,p.nps0);
  printf("invalid init resulting Lpp=%g fault=%d\n",a.p.Lpp,a.fault_);
  mmg_params_kvlcc2(&p); mmg_plant_init(&a,&p,p.u0,p.nps0);
  mmg_plant_step(&a,5,-0.02); printf("negative dt x=%.9g rudder=%.9g fault=%d\n",a.s.x,a.s.delta_act,a.fault_);
}
