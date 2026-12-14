// copyright 2019-2025 m-waves

#include <stdexcept>
#include <string.h>
#include "esp_log.h"

#include <math.h>
// #include <cmath>
#include <inttypes.h>

#include "phase.h"
// #include "hbridge.h"
#include "dapp.hpp"

// #include "esp_heap_trace.h"

//////////////////////////////////// mLoad //////////////////////////////////////////////
// mechanical  load matrix   dot x  = A*x + B*f

// void mLoad::set_mLoad(dspm::Mat* A, dspm::Mat* B, mLoad_config_t * p)
void mLoad::set_mLoad(mLoad_config_t * p)
{
    // this->A     = p->A;
    // this->B     = p->B;
    // this->x     = p->x;
    // this->x_dot = p->x_dot;
    ///////////
    this->A_MAT      = p->A_MAT;
    this->B_MAT      = p->B_MAT;
    this->x_VEC      = p->x_VEC;
    this->x_dot_VEC  = p->x_dot_VEC;
    ///////////

    if (this->A_MAT!=NULL) {
        ////////
        *(A_MAT  )  = -p->fric/p->mass; *(A_MAT+1)  = -p->k_spr/p->mass;
        *(A_MAT+2)  = 1.0;              *(A_MAT+3)  = 0.0;

        *(B_MAT) = 1.0/p->mass;         *(B_MAT+1)  = 0.0;
        ////////

        ESP_LOGI(__func__, "A_MAT: %f %f %f %f, B_MAT: %f %f", *(A_MAT  ), *(A_MAT+1),*(A_MAT+2) , *(A_MAT+3), *(B_MAT ), *(B_MAT+1));
    } 
}

void mLoad::set_mLoad(mLoad_config_t * p, char * id)
{
    strcpy(this->name, id);  // this->name = id;
    mLoad::set_mLoad(p);
    ESP_LOGI("set_mLoad", "  name: %s,  *A_MAT %p", name,  A_MAT);
}

// get the copy of this mLoad  to p with the name
void mLoad::get_mLoad(mLoad_config_t * p, char * id)
{
    strcpy(id, this->name); // *id = *this->name;
    // this = p;
    memcpy(p, this, sizeof(mLoad_config_t));
    ESP_LOGI("get_mLoad", "  name: %s,  *A_MAT %p", name,  A_MAT);
}


void mLoad::set_stateVec(float acc, float vel, float pos) 
{
    *(x_VEC )         = vel;      *(x_VEC+1)     = pos;
    *(x_dot_VEC )     = acc;      *(x_dot_VEC+1) = vel;
}

mLoad::mLoad() 
{
    ESP_LOGI("mLoad", "constructor 0   A_MAT %p", A_MAT);
}

mLoad::mLoad(mLoad_config_t * p) 
{
    mLoad::set_mLoad(p);
    ESP_LOGI("mLoad", "constructor 1   A_MAT %p", A_MAT);
}

mLoad::mLoad(mLoad_config_t * p, char * id) 
{
    strcpy(this->name, id);
    mLoad::set_mLoad(p);
    ESP_LOGI("mLoad", "constructor 2 name: %s,  A_MAT %p", name, A_MAT);
}

mLoad::~mLoad()
{
    ESP_LOGI("mLoad", "destructor mass %f, fric %f", mass, fric);
}

////////////////////////////////// inductor ////////////////////////////////////////////////
void inductor::set_inductor( inductor_config_t * p)
{
    this->l     = p->l;       // 1 mh
    this->r     = p->r;       // 0.1 ohm
    this->I     = p->I;     // initial condition
    this->VS    = p->VS;

    this->dt    = p->dt;      // time increment 100 us
    this->HB_config = p->HB_config;  // use memcopy

    HB.set_hb(&HB_config);

    this->l_inv = 1./l;    // inverse of inductance
    this->dt_i = 1./dt;
    this->IS_old=NULL;
    // this->set_VS = p->set_VS;
    ESP_LOGI("set_inductor( *p)", " L: %f, R: %f, dt: %f", l, r, dt);

}
// gets the copy of this inductor into p
void inductor::get_inductor( inductor_config_t * p)
{
    memcpy(p, this, sizeof(inductor_config_t *));
}

inductor::inductor()
{
    inductor_config_t temp_indctr_conf {
        .l = 1e-3, .r = 0.1, 
        .I  = NULL,              //initial current
        .VS = NULL,
        .dt =100.e-6,
        .HB_config = {.V_B=16.0, .dt=1e-4, .th=0.025, .P = 0.1 },
    };
    set_inductor(&temp_indctr_conf);
    HB.set_hb(&temp_indctr_conf.HB_config);
    ESP_LOGI("indctr c0", " L: %f, R: %f, dt: %f", l, r, dt);
} 
#ifdef _DOUBLE_ 
inductor::inductor(float l, float r, double dt, char * id)
#else
inductor::inductor(float l, float r, float dt, char * id)
#endif // _DOUBLE_ 
{
    // this->name  = id;
    strcpy(this->name, id);
    inductor_config_t temp_indctr_conf {
            .l = l, .r = r, 
            .I  = NULL,              //initial current
            .VS = NULL,
            .dt = dt,
            .HB_config = {
                .V_B=16.0, .dt=1e-4, .th=0.025, .P = 0.1
            },
        };
    set_inductor(&temp_indctr_conf);
    HB.set_hb(&temp_indctr_conf.HB_config);

    ESP_LOGI("indctr c1a", "  name: %s,  L: %f, R: %f, dt: %f", name, l, r, dt);
}

inductor::inductor(inductor_config_t * p)
{
    set_inductor(p);
    HB_config = p->HB_config;
    HB.set_hb(&HB_config);       //inductor's hb setup
    ESP_LOGI("indctr c1", " L: %f, R: %f, dt: %f", l, r, dt);
}

inductor::inductor(inductor_config_t * p, char * id)
{
    // this->name = id;
    strcpy(this->name, id);
    set_inductor(p);
    HB_config = p->HB_config;
    HB.set_hb(&HB_config);       //inductor's hb setup
    (this->HB).set_hb(&(p->HB_config));   //inductor's hb setup

    ESP_LOGI("indctr c2", " name %s: this %p, L: %f, R: %f, dt: %f", name, this, l, r, dt);
}

inductor::~inductor()
{
    ESP_LOGI("indctr ~", " this %p, L: %f, R: %f, dt: %f",  this, l, r, dt);
}
// computes I(t+h) = I(t) + dI*h    where dI/dt = (1/L)(V - R*I)
// Later use RK4
float inductor::update_I(float *VS) {
  // float i_dot_=(VS-I*r)*l_inv;
  *(this->I) = *(this->I)+ (*VS- (*this->I)*this->r) * this->l_inv * this->dt;
  return *(this->I);
}

// di/dt = (V-R I)/L
float inductor::get_I_dot (float *VS)
{
  return (*VS- (*this->I)*this->r) * this->l_inv;
}

// if the inductor is driven by a current source IS, V = R IS + L d IS/dt
float inductor::v(float *IS) {
  float v_ = (this->r)*(*(this->I)) + (this->l)*(*IS-*IS_old)*dt_i;
  *IS_old  = *IS;
  return v_;
}

////////////////////////////////// phaseCoil ////////////////////////////////////////////////
void phaseCoil::set_phaseCoil (phaseCoil_config_t * p)
// void phaseCoil::set_phaseCoil (dspm::Mat* L, dspm::Mat* R, phaseCoil_config_t * p)
{
    // this->name        = p->name;

    this->L_MAT       = p->L_MAT;
    this->R_MAT       = p->R_MAT;
    this->I_VEC       = p->I_VEC;
    this->V_VEC       = p->V_VEC;

    this->n_ph        = p->n_ph;
    this->n_slots     = p->n_slots;
    this->type        = p->type;

    this->r_airgap    = p->r_airgap;
    this->s_coupling  = p->s_coupling;

    this->n_pp        = p->n_slots/(2*n_ph);  // in two phase system, 4 slot per period 
    this->k           = n_pp/r_airgap; // M_TWOPI/( M_TWOPI*this->r_airgap/this->n_pp );

    // std::cout << "set_phaseCoil: coil begin" <<"\n";
    for (int k=0; k<n_ph; k++)     {     // use memcpy  this->ConfigCoil[k] = p->ConfigCoil[k];
        memcpy(&(this->ConfigCoil[k]), &(p->ConfigCoil[k]), sizeof(inductor_config_t));
        coil[k].set_inductor(&(p->ConfigCoil[k]));
        // std::cout << "coil["<< k <<"].l=  "<< coil[k].l<<"\n";
    }
 
    //////// nsm 250810
    // set L_MAT and R_MAT
    if (n_ph ==1 ) {  *(L_MAT  ) = ConfigCoil[0].l;  *(R_MAT  ) = ConfigCoil[0].r; }
    else if (n_ph == 2) {
        *(L_MAT  )  =  ConfigCoil[0].l;   *(L_MAT+1) = 0.;
        *(L_MAT+2)  =  0.;                *(L_MAT+3) = ConfigCoil[1].l;

        *(R_MAT  ) =  ConfigCoil[0].r;    *(R_MAT+1) =  0.;         
        *(R_MAT+2) =  0.;                 *(R_MAT+3) =  ConfigCoil[1].r; 
    } else  if (n_ph == 3) {
        for (int m = 0; m<3; m++) {
            for (int n = 0; n<3; n++) {
                *(L_MAT+n+3*m) = s_coupling * sqrt(ConfigCoil[m].l*ConfigCoil[n].l)*cos(M_PI*m/3-M_PI*n/3);
            }
            *(L_MAT+4*m) = ConfigCoil[m].l;
            *(R_MAT+4*m) = ConfigCoil[m].r;
        }
    }

    /////////
    I_VEC       = (ConfigCoil[0].I);
    // I_VEC+1     = (ConfigCoil[1].I);
    float * i_vec_nxt = I_VEC+1; 
    i_vec_nxt   = (ConfigCoil[1].I);

    ESP_LOGI("set_phaseCoil", " L_MAT: %f %f %f %f, R_MAT: %f %f %f %f", 
             *(L_MAT ), *(L_MAT+1), *(L_MAT+2), *(L_MAT+3), *(R_MAT ), *(R_MAT+1), *(R_MAT+2), *(R_MAT+3));
}

void phaseCoil::get_phaseCoil (phaseCoil_config_t * p)
{
    memcpy(p, this, sizeof(phaseCoil_config_t));
    ESP_LOGI("get_phaseCoil", "            n_ph: %i, n_pp %i",  n_ph, n_pp);

}

void phaseCoil::set_phaseCoil (phaseCoil_config_t * p, char * id)
{
    // this->name = id;
    strcpy(this->name, id);
    ESP_LOGI(__func__, "  name: %s", name);
    phaseCoil::set_phaseCoil(p);
}

void phaseCoil::get_phaseCoil (phaseCoil_config_t * p, char * id)
{
    // *id = *this->name;
    strcpy(id, this->name);
    ESP_LOGI(__func__, "  name: %s", name);
    phaseCoil::get_phaseCoil(p);
}

phaseCoil::phaseCoil()
{
    // phaseCoil_config_t deflt_conf {
    //     .n_ph        = 3,       // number of phases 
    //     .n_slots     = 24,
    //     .type        = 1,        // radial field
    //     .r_airgap    = 0.05,    // 5 cm
    //     .s_coupling  = 0.9,     // intra assembly one phase wire to another phase wire coupling, magnetic coupling betwwen shifted phase wire
    // ////
    //     .ConfigCoil = {
    //             {   
    //             .l=0.0010, .r = 0.10,  .I=0.0, .VS=0.0, .dt=1.e-4, 
    //             .HB_config = { .V_B=4.0, .dt=1e-4, .th=0.025, .P = 0.1 },
    //             },
    //             {
    //             .l=0.0011, .r = 0.11,  .I=0.0, .VS=0.0, .dt=1.e-4, 
    //             .HB_config = { .V_B=4.0, .dt=1e-4, .th=0.025, .P = 0.1 },
    //             },
    //             {
    //             .l=0.0012, .r = 0.12,  .I=0.0, .VS=0.0, .dt=1.e-4, 
    //             .HB_config = { .V_B=4.0, .dt=1e-4, .th=0.025, .P = 0.1 },
    //             },
    //         },
    //     .L     = NULL, //&L_M,
    //     .R     = NULL, //&R_M,
    //     .I     = NULL, //&I_M,
    //     // .I_dot = NULL; //&I_M_dot,
    //     .V     = NULL, //&V_M,
    ESP_LOGI("phaseCoil", "   cnstrctr0   phaseCoil.L* : %p   phaseCoil.R*:   %p", L_MAT, R_MAT);
};
////////


phaseCoil::phaseCoil (phaseCoil_config_t * p)
{
    phaseCoil::set_phaseCoil(p);  
    // phaseCoil::init_stateVec();   

    ESP_LOGI("phaseCoil", "constructor 1, L_MAT: %p ", &L_MAT);
    ESP_LOGI("         ", "             n_ph: %i, n_pp %i", n_ph, n_pp);
    for (int k =0; k<n_ph; k++){
        ESP_LOGI("         ", "            &coil[%i] = %p", k, &coil[k]);
    }
}

phaseCoil::phaseCoil (phaseCoil_config_t * p, char * id)
{
    // this->name = id;
    strcpy(this->name, id);
    phaseCoil::set_phaseCoil(p);  
    // phaseCoil::init_stateVec();   

    // ESP_LOGI("phaseCoil", "constructor 2, &L: %p ", &L);
    ESP_LOGI("phaseCoil", "constructor 2, L_MAT: %p ", L_MAT);
    ESP_LOGI("         ", "name: %s, n_ph: %i, n_pp %i", name,  n_ph, n_pp);
    for (int k =0; k<n_ph; k++){
        ESP_LOGI("         ", "            &coil[%i] = %p", k, &coil[k]);
    }
}

phaseCoil::~phaseCoil()
{
    // ESP_LOGI("phaseCoil", "destructor      L: %p  R: %p", L, R); 
    ESP_LOGI("phaseCoil", "destructor 2, L_MAT: %p ", L_MAT);
    ESP_LOGI("         ", "             n_ph: %i, n_pp %i", n_ph, n_pp);
}

////////////////////////////////// dapp ////////////////////////////////////////////////

void dapp::init_DAPP(dapp_config_t * p)
{
    // this->M = p->M;
    // this->F = p->F;

    // this->LPM_I_SS  = p->LPM_I_SS; 
    // this->LPM_I_MM  = p->LPM_I_MM;
    // this->LPM_I_SM  = p->LPM_I_SM;

    this->M_MAT = p->M_MAT;
    this->F_MAT = p->F_MAT;

    this->LPM_I_SS_MAT  = p->LPM_I_SS_MAT; 
    this->LPM_I_MM_MAT  = p->LPM_I_MM_MAT;
    this->LPM_I_SM_MAT  = p->LPM_I_SM_MAT;

    this->c_coupling = p->c_coupling;

    stator.set_phaseCoil((p->StatorConf), "dap_s");          // nsm 20250715
    mover.set_phaseCoil ((p->MoverConf),  "dap_m");
    mload.set_mLoad     ((p->MLoadConf),  "dap_load");       // mechanical load  mass, fric, k_spr

    this->m_c   = this->c_coupling * sqrt( p->StatorConf->ConfigCoil[0].l* p->MoverConf->ConfigCoil[0].l); 
    this->m_c_i = 1./this->m_c;
    this->k     = stator.k;
    this->k_i   = 1./this->k; 

    this->k_m_c = stator.k * this->m_c;
    this->k_m_c_i = 1./k_m_c;

    // link matrices and vectors

    this->L_S_MAT     = stator.L_MAT;
    this->R_S_MAT     = stator.R_MAT; 

    this->I_S_VEC     = stator.I_VEC;
    this->I_S_dot_VEC = stator.I_dot_VEC;
    this->V_S_VEC     = stator.V_VEC;
    this->VS_S_VEC    = stator.VS_VEC;   

    this->L_M_MAT     = mover.L_MAT;
    this->R_M_MAT     = mover.R_MAT;

    this->I_M_VEC     = mover.I_VEC;
    this->I_M_dot_VEC = mover.I_dot_VEC;
    this->V_M_VEC     = mover.V_VEC;
    this->VS_M_VEC    = mover.VS_VEC;  
    
    // matrix inversion parameters
    // for symmetric 2 phase system   it is assumed coils in stator identical and it is assumed coils in stator identical
    this->l_s    = stator.coil[0].l;  // stator inductance
    this->l_m    = mover.coil[0].l;   // mover inductance
    this->r_s    = stator.coil[0].r;
    this->r_m    = mover.coil[0].r;
    // float * m_c    = &m_c;
    this->D        =  l_s*l_m - m_c*m_c;
    this->D_i      =  1.0/D;
    this->a_s      =  l_m*D_i;
    this->a_m      =  l_s*D_i;
    this->b        = -m_c*D_i;

    ////////
    *(LPM_I_SS_MAT  ) = a_s; *(LPM_I_SS_MAT+1) = 0.0;
    *(LPM_I_SS_MAT+2) = 0.0; *(LPM_I_SS_MAT+3) = a_s;

    *(LPM_I_MM_MAT  ) = a_m; *(LPM_I_MM_MAT+1) = 0.0;
    *(LPM_I_MM_MAT+2) = 0.0; *(LPM_I_MM_MAT+3) = a_m;
    ////////
    
    //initial mutual indunctance mutual force matrix
    float d_ang_s = M_PI/stator.n_ph;
    float d_ang_m = M_PI/mover.n_ph;
    for (int m = 0 ; m < stator.n_ph ; m++) {       // rows
        for (int n = 0 ; n <  mover.n_ph ; n++) {   //cols
////////
            *(M_MAT        + n + stator.n_ph*m)  =    m_c*cos(m*d_ang_s-n*d_ang_m);
            *(F_MAT        + n + stator.n_ph*m)  = -k_m_c*sin(m*d_ang_s-n*d_ang_m);
            *(LPM_I_SM_MAT + n + stator.n_ph*m)  =      b*cos(m*d_ang_s-n*d_ang_m);
////////

        }
        // set matrix diagonal elements
    }
    ESP_LOGI(__func__, "   c_coupling: %f, m_c: %f ", c_coupling, m_c);
    // ESP_LOGI("      ", "  stator.n_ph: %i,           mover.n_ph %i", stator.n_ph, mover.n_ph);
    ESP_LOGI(__func__, "   stator.k %f, mover.k %f", stator.k, mover.k);
    ESP_LOGI(__func__, "   l_s      %f, l_m     %f", l_s, l_m);
   
}

dapp::dapp(dapp_config_t * p)
{ 
    // this->name = p->name;

    dapp::init_DAPP(p);
    // ESP_LOGI("dapp ", "      cnstrctr 1, &M: %p , &F: %p", &M, &F);
    ESP_LOGI("dapp ", "      cnstrctr 1, M_MAT: %p , F_MAT: %p", M_MAT, F_MAT);

}

dapp::dapp(dapp_config_t * p, char * id)
{ 
    // this->name = id;
    strcpy(this->name, id);
    dapp::init_DAPP(p);
    // ESP_LOGI("dapp ", "      cnstrctr 2:  %s &M: %p , &F: %p", name, &M, &F);
    ESP_LOGI("dapp ", "      cnstrctr 2, %s, M_MAT: %p , F_MAT: %p", name, M_MAT, F_MAT);

}

dapp::dapp()
{
    c_coupling = 0.8; //default c_coupling
    // this->M = NULL;
    // this->F = NULL;
    // ESP_LOGI("dapp ", "  cnstrctr 0, &M: %p , &F: %p", M, F);
    ESP_LOGI("dapp ", " cnstrctr 0,  M_MAT: %p , F_MAT: %p", M_MAT, F_MAT);

}

// x is the shift of mover relative to stator 
dapp::~dapp()
{

    ESP_LOGI("dapp ", "dstrctr  M_MAT: %p , F_MAT: %p", M_MAT, F_MAT);

}

// update M and  H, matrix of class object
// calculates  any M, F, LPM_I_SM  for a given x 
// void dapp::update_mat (float x, dspm::Mat* M, dspm::Mat* F, dspm::Mat* LPM_I_SM)
// {
//     // float ang_mech = stator.k *  x->data[1];     // the wave number k.x  x(1,0) is position
//     float ang_mech = stator.k *  x;                 // scalar x
//     // float k_m_c = stator.k * m_c;
    
//     if (stator.n_ph ==2) {
//         phase2_t ph2 = get_phase2(ang_mech);
//         // ESP_LOGI("update_mat", " ang_mech: %f, c: ph2.c: %f, ph2.s: %f", ang_mech, ph2.c, ph2.s);
    
//         M->data[0]=   m_c*ph2.c;                  M->data[1]= m_c*ph2.s;
//         // M->data[2]= -m_c*ph2.s;                  M->data[3]= m_c*ph2.c;
//         M->data[2]= -M->data[1];                  M->data[3]= M->data[0];
    
//         F->data[0]= -k_m_c*ph2.s;                 F->data[1]=  k_m_c*ph2.c;
//         // F->data[2]= -k_m_c*ph2.c;                F->data[3]= -k_m_c*ph2.s;
//         F->data[2]= -F->data[1];                  F->data[3]= F->data[0];
 
//         LPM_I_SM->data[0]=   b*ph2.c;             LPM_I_SM->data[1]= b*ph2.s;
//         LPM_I_SM->data[2]= -LPM_I_SM->data[1];    LPM_I_SM->data[3]= LPM_I_SM->data[0];
//         }
//     else if (stator.n_ph ==3) {
//         phase3_t ph3c = get_phase3(ang_mech);
//         phase3_t ph3s = get_phase3(ang_mech + 0.5*M_PI);  // 
//         ESP_LOGI("update_mat", " ang_mech: %f, c: ph3c.u: %f, ph3c.v: %f ph3c.w: %f", ang_mech, ph3c.u, ph3c.v, ph3c.w);
//         ESP_LOGI("update_mat", " *************** for 3 phase rework needed****************");
    
//         M->data[0]=  m_c*ph3c.u;       M->data[1]=  m_c*ph3c.v;       M->data[2]= m_c*ph3c.w;
//         M->data[3]= -m_c*ph3c.w;       M->data[4]=  m_c*ph3c.u;       M->data[5]= m_c*ph3c.v;
//         M->data[6]= -m_c*ph3c.v;       M->data[7]= -m_c*ph3c.w;       M->data[8]= m_c*ph3c.u;
    
//         F->data[0]=  k_m_c*ph3s.u;     F->data[1]= k_m_c*ph3s.v;      F->data[2]= k_m_c*ph3s.w;
//         F->data[3]= -k_m_c*ph3s.w;     F->data[4]= k_m_c*ph3s.u;      F->data[5]= k_m_c*ph3s.v;
//         F->data[6]= -k_m_c*ph3s.v;     F->data[7]=-k_m_c*ph3s.w;      F->data[8]= k_m_c*ph3s.u;
    
//         LPM_I_SM->data[0]=  b*ph3c.u;  LPM_I_SM->data[1]=  b*ph3c.v;  LPM_I_SM->data[2]= b*ph3c.w;
//         LPM_I_SM->data[3]= -b*ph3c.w;  LPM_I_SM->data[4]=  b*ph3c.u;  LPM_I_SM->data[5]= b*ph3c.v;
//         LPM_I_SM->data[6]= -b*ph3c.v;  LPM_I_SM->data[7]= -b*ph3c.w;  LPM_I_SM->data[8]= b*ph3c.u;
//     }
// }

// update M and  H, matrix of class object
// void dapp::update_mat () // Mat* M, Mat* F, Mat* x)
// {
//     float ang_mech = this->stator.k *  this->mload.x->data[1];     //the wave number k.x  x(1,0) is position
//     // float k_m_c = stator.k * m_c;
    
//     if (stator.n_ph ==2) {
//         phase2_t ph2 = get_phase2(ang_mech);
//         // ESP_LOGI("update_mat", " ang_mech: %f, c: ph2.c: %f, ph2.s: %f", ang_mech, ph2.c, ph2.s);
    
//         M->data[0]=   m_c*ph2.c;                M->data[1]= m_c*ph2.s;     // M->data[2]= -m_c*ph2.s;                 M->data[3]= m_c*ph2.c;
//         M->data[2]= -M->data[1];                M->data[3]= M->data[0];
    
//         F->data[0]= -k_m_c*ph2.s;               F->data[1]=  k_m_c*ph2.c;  // F->data[2]= -k_m_c*ph2.c;              F->data[3]= -k_m_c*ph2.s;
//         F->data[2]= -F->data[1];                F->data[3]= F->data[0];
 
//         LPM_I_SM->data[0]=   b*ph2.c;           LPM_I_SM->data[1]= b*ph2.s;
//         LPM_I_SM->data[2]= -LPM_I_SM->data[1];  LPM_I_SM->data[3]= LPM_I_SM->data[0];
    
//         }
//     else if (stator.n_ph ==3) {
//         phase3_t ph3c = get_phase3(ang_mech);
//         phase3_t ph3s = get_phase3(ang_mech + 0.5*M_PI);  // 
//         // ESP_LOGI("update_mat", " ang_mech: %f, c: ph3c.u: %f, ph3c.v: %f ph3c.w: %f", ang_mech, ph3c.u, ph3c.v, ph3c.w);
    
//         M->data[0]=  m_c*ph3c.u;       M->data[1]=  m_c*ph3c.v;     M->data[2]= m_c*ph3c.w;
//         M->data[3]= -m_c*ph3c.w;       M->data[4]=  m_c*ph3c.u;     M->data[5]= m_c*ph3c.v;
//         M->data[6]= -m_c*ph3c.v;       M->data[7]= -m_c*ph3c.w;     M->data[8]= m_c*ph3c.u;
    
//         F->data[0]=  k_m_c*ph3s.u;     F->data[1]= k_m_c*ph3s.v;    F->data[2]= k_m_c*ph3s.w;
//         F->data[3]= -k_m_c*ph3s.w;     F->data[4]= k_m_c*ph3s.u;    F->data[5]= k_m_c*ph3s.v;
//         F->data[6]= -k_m_c*ph3s.v;     F->data[7]=-k_m_c*ph3s.w;    F->data[8]= k_m_c*ph3s.u;

//         LPM_I_SM->data[0]=  b*ph3c.u;  LPM_I_SM->data[1]=  b*ph3c.v;  LPM_I_SM->data[2]= b*ph3c.w;
//         LPM_I_SM->data[3]= -b*ph3c.w;  LPM_I_SM->data[4]=  b*ph3c.u;  LPM_I_SM->data[5]= b*ph3c.v;
//         LPM_I_SM->data[6]= -b*ph3c.v;  LPM_I_SM->data[7]= -b*ph3c.w;  LPM_I_SM->data[8]= b*ph3c.u;
//     }
// }

// dspm::Mat LPM_SS  = stator.L;  //->L; 
// dspm::Mat LPM_MM  = mover.L ;  //->L;;  
// update M_MAT and  F_MAT, LPMI_SM_MAT 
void dapp::update_MAT () 
{
    float ang_mech = this->stator.k *  (*(this->mload.x_VEC+1));     //the wave number k.x  position
    // float k_m_c = stator.k * m_c;
    
#ifndef _ThreePhase_  // if (stator.n_ph ==2) {

    phase2_t ph2 = get_phase2(ang_mech);

    *(M_MAT  ) =    m_c*ph2.c;               *(M_MAT+1) =  m_c*ph2.s;     // M->data[2]= -m_c*ph2.s;                 M->data[3]= m_c*ph2.c;
    *(M_MAT+2) = -(*(M_MAT+1));              *(M_MAT+3) = *(M_MAT);

    *(F_MAT  ) = -k_m_c*ph2.s;               *(F_MAT+1)= k_m_c*ph2.c;    // F->data[2]= -k_m_c*ph2.c;              F->data[3]= -k_m_c*ph2.s;
    *(F_MAT+2) = -(*(F_MAT+1));              *(F_MAT+3)= *(F_MAT) ;

    *(LPM_I_SM_MAT  )=   b*ph2.c;            *(LPM_I_SM_MAT+1)= b*ph2.s;
    *(LPM_I_SM_MAT+2)= -(*(LPM_I_SM_MAT+1)); *(LPM_I_SM_MAT+3)= *(LPM_I_SM_MAT  );
#endif // _ThreePhase_

#ifdef _ThreePhase_      // if (stator.n_ph ==3) {
    phase3_t ph3c = get_phase3(ang_mech);
    phase3_t ph3s = get_phase3(ang_mech + 0.5*M_PI);  // 
    // ESP_LOGI("update_mat", " ang_mech: %f, c: ph3c.u: %f, ph3c.v: %f ph3c.w: %f", ang_mech, ph3c.u, ph3c.v, ph3c.w);

    *(M_MAT+0)=  m_c*ph3c.u;        *(M_MAT+1)=  m_c*ph3c.v;       *(M_MAT+2)= m_c*ph3c.w;
    *(M_MAT+3)= -m_c*ph3c.w;        *(M_MAT+4)=  m_c*ph3c.u;       *(M_MAT+5)= m_c*ph3c.v;
    *(M_MAT+6)= -m_c*ph3c.v;        *(M_MAT+7)= -m_c*ph3c.w;       *(M_MAT+8)= m_c*ph3c.u;

    *(F_MAT+0)=  k_m_c*ph3s.u;      *(F_MAT+1)= k_m_c*ph3s.v;      *(F_MAT+2)= k_m_c*ph3s.w;
    *(F_MAT+3)= -k_m_c*ph3s.w;      *(F_MAT+4)= k_m_c*ph3s.u;      *(F_MAT+5)= k_m_c*ph3s.v;
    *(F_MAT+6)= -k_m_c*ph3s.v;      *(F_MAT+7)=-k_m_c*ph3s.w;      *(F_MAT+8)= k_m_c*ph3s.u;

    *(LPM_I_SM_MAT+0) =  b*ph3c.u;  *(LPM_I_SM_MAT+1)=  b*ph3c.v;  *(LPM_I_SM_MAT+2)= b*ph3c.w;
    *(LPM_I_SM_MAT+3) = -b*ph3c.w;  *(LPM_I_SM_MAT+4)=  b*ph3c.u;  *(LPM_I_SM_MAT+5)= b*ph3c.v;
    *(LPM_I_SM_MAT+6) = -b*ph3c.v;  *(LPM_I_SM_MAT+7)= -b*ph3c.w;  *(LPM_I_SM_MAT+8)= b*ph3c.u;
#endif // __ThreePhase_
}









