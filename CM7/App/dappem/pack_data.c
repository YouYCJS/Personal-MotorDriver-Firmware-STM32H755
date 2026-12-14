// collect data for dappem, including configuration and signal processing resources
#include "dappem_global.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

// collect diagnostic data for dappem, send to plotting client via serial or udp
void pack_data(void * p)
{
    int idx = ((dapp_data_16_t * )p)->w_idx;

    dapp_data_t * pS = &(((dapp_data_16_t *) p)->dap_samples[idx]);

    // pS->x[0]    =  x_hat_m_dot;         pS->x[1] = x_hat_s_dot;
    pS->x[0]    =  x_VEC[0];         pS->x[1] = x_VEC[1];
    // pS->x[0]    =  x_hat_s_dot;         pS->x[1] = x_hat_s;
    pS->I_ref[0] =  I_M_ref_VEC[0];  pS->I_ref[1] =  I_M_ref_VEC[1];  pS->I_ref[2] =  I_S_ref_VEC[0];  pS->I_ref[3] =  I_S_ref_VEC[1];
    pS->I_   [0] =  I_M_VEC[0];      pS->I_   [1] =  I_M_VEC[1];      pS->I_   [2] =  I_S_VEC[0];      pS->I_   [3] =  I_S_VEC[1];
    pS->VS   [0] =  VS_M_VEC[0];     pS->VS   [1] =  VS_M_VEC[1];     pS->VS   [2] =  VS_S_VEC[0];     pS->VS   [3] =  VS_S_VEC[1];
    pS->V_tld[0] =  adc_mover[0];    pS->V_tld[1] =  adc_mover[1];    pS->V_tld[2] =  adc_stator[0];   pS->V_tld[3] =  adc_stator[1];
    pS->resolver[0] = 0.5f * (x_hat_s - x_hat_m);
    pS->resolver[1] = x_hat_m_dot - x_hat_s_dot;
    idx ++;
    ((dapp_data_16_t * )p)->w_idx = idx;

    if (idx ==((dapp_data_16_t * )p)->n_samples/2)      {  //16

        // ((dapp_data_16_t * )p)->w_idx = 0;
        // data ready to send
        // printf("next w_idx,  %i \n", idx);
        ((dapp_data_16_t * )p)->r_idx = 0;
        if (data_rdy_sem != NULL) {
            xSemaphoreGive(data_rdy_sem);     //signal udp_server ok to send
        }

    } else if (idx ==((dapp_data_16_t * )p)->n_samples) { //32
        ((dapp_data_16_t * )p)->r_idx = ((dapp_data_16_t * )p)->n_samples/2;
        ((dapp_data_16_t * )p)->w_idx = 0;
        if (data_rdy_sem != NULL) {
            xSemaphoreGive(data_rdy_sem);   //signal udp_server ok to send
        }

        // data ready to send
        // printf("next w_idx,  %i \n", idx);
    }
}
