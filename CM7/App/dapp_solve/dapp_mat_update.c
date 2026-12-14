#include "dappem_global.h"

#include "phase.h"

void dapp_mat_update(void)
{
    float ang_mech = wrap_angle_0_2pi(g_dappem_model.k * x_VEC[1]);

#ifndef _ThreePhase_
    phase2_t ph2 = get_phase2_wrapped(ang_mech);

    M_MAT[0][0] = g_dappem_model.m_c * ph2.c;
    M_MAT[0][1] = g_dappem_model.m_c * ph2.s;
    M_MAT[1][0] = -M_MAT[0][1];
    M_MAT[1][1] = M_MAT[0][0];

    F_MAT[0][0] = -g_dappem_model.k_m_c * ph2.s;
    F_MAT[0][1] = g_dappem_model.k_m_c * ph2.c;
    F_MAT[1][0] = -F_MAT[0][1];
    F_MAT[1][1] = F_MAT[0][0];

    LPM_I_SM_MAT[0][0] = g_dappem_model.b * ph2.c;
    LPM_I_SM_MAT[0][1] = g_dappem_model.b * ph2.s;
    LPM_I_SM_MAT[1][0] = -LPM_I_SM_MAT[0][1];
    LPM_I_SM_MAT[1][1] = LPM_I_SM_MAT[0][0];
#else
    phase3_t ph3c = get_phase3_wrapped(ang_mech);
    phase3_t ph3s = get_phase3_wrapped(wrap_angle_0_2pi(ang_mech + 0.5f * 3.1415926535f));

    M_MAT[0][0] = g_dappem_model.m_c * ph3c.u;
    M_MAT[0][1] = g_dappem_model.m_c * ph3c.v;
    M_MAT[0][2] = g_dappem_model.m_c * ph3c.w;
    M_MAT[1][0] = -g_dappem_model.m_c * ph3c.w;
    M_MAT[1][1] = g_dappem_model.m_c * ph3c.u;
    M_MAT[1][2] = g_dappem_model.m_c * ph3c.v;
    M_MAT[2][0] = -g_dappem_model.m_c * ph3c.v;
    M_MAT[2][1] = -g_dappem_model.m_c * ph3c.w;
    M_MAT[2][2] = g_dappem_model.m_c * ph3c.u;

    F_MAT[0][0] = g_dappem_model.k_m_c * ph3s.u;
    F_MAT[0][1] = g_dappem_model.k_m_c * ph3s.v;
    F_MAT[0][2] = g_dappem_model.k_m_c * ph3s.w;
    F_MAT[1][0] = -g_dappem_model.k_m_c * ph3s.w;
    F_MAT[1][1] = g_dappem_model.k_m_c * ph3s.u;
    F_MAT[1][2] = g_dappem_model.k_m_c * ph3s.v;
    F_MAT[2][0] = -g_dappem_model.k_m_c * ph3s.v;
    F_MAT[2][1] = -g_dappem_model.k_m_c * ph3s.w;
    F_MAT[2][2] = g_dappem_model.k_m_c * ph3s.u;

    LPM_I_SM_MAT[0][0] = g_dappem_model.b * ph3c.u;
    LPM_I_SM_MAT[0][1] = g_dappem_model.b * ph3c.v;
    LPM_I_SM_MAT[0][2] = g_dappem_model.b * ph3c.w;
    LPM_I_SM_MAT[1][0] = -g_dappem_model.b * ph3c.w;
    LPM_I_SM_MAT[1][1] = g_dappem_model.b * ph3c.u;
    LPM_I_SM_MAT[1][2] = g_dappem_model.b * ph3c.v;
    LPM_I_SM_MAT[2][0] = -g_dappem_model.b * ph3c.v;
    LPM_I_SM_MAT[2][1] = -g_dappem_model.b * ph3c.w;
    LPM_I_SM_MAT[2][2] = g_dappem_model.b * ph3c.u;
#endif
}
