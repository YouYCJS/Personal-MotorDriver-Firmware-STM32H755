
#include <string.h>
#include "esp_log.h"
#include "dapp_types.h"


void Matrix_verification(void)
{
    ESP_LOGI(__func__," **** begin matrices verification 1 ****");

    ESP_LOGI(__func__, " A_MAT: %f %f %f %f, B_MAT: %f %f",  
        A_MAT[0][0], A_MAT[0][1], A_MAT[1][0], A_MAT[1][1],    B_MAT[0], B_MAT[1]);

    ESP_LOGI(__func__," L_S_MAT: %f %f %f %f", L_S_MAT[0][0], L_S_MAT[0][1], L_S_MAT[1][0], L_S_MAT[1][1]);

    ESP_LOGI(__func__," R_S_MAT:%f %f %f %f",  R_S_MAT[0][0], R_S_MAT[0][1], R_S_MAT[1][0], R_S_MAT[1][1]);

    ESP_LOGI(__func__," L_M_MAT: %f %f %f %f", L_M_MAT[0][0], L_M_MAT[0][1], L_M_MAT[1][0], L_M_MAT[1][1]);

    ESP_LOGI(__func__," R_M_MAT: %f %f %f %f",  R_M_MAT[0][0], R_M_MAT[0][1], R_M_MAT[1][0], R_M_MAT[1][1]);

    ESP_LOGI(__func__," M_MAT: %f %f %f %f",    M_MAT[0][0],   M_MAT[0][1], M_MAT[1][0], M_MAT[1][1]);

    ESP_LOGI(__func__," F_MAT: %f %f %f %f",    F_MAT[0][0],   F_MAT[0][1], F_MAT[1][0], F_MAT[1][1]);
    ESP_LOGI(__func__," **** end DAPPEM matrices ****");

    ESP_LOGI(__func__," **** begin inverse verification ****");

    ESP_LOGI(__func__," LPM_I_SS_MAT:%f %f %f %f",  LPM_I_SS_MAT[0][0], LPM_I_SS_MAT[0][1], LPM_I_SS_MAT[1][0], LPM_I_SS_MAT[1][1]);
    
    ESP_LOGI(__func__," LPM_I_MM_MAT: %f %f %f %f", LPM_I_MM_MAT[0][0], LPM_I_MM_MAT[0][1], LPM_I_MM_MAT[1][0], LPM_I_MM_MAT[1][1]);

    ESP_LOGI(__func__," LPM_I_SM_MAT:%f %f %f %f",  LPM_I_SM_MAT[0][0], LPM_I_SM_MAT[0][1], LPM_I_SM_MAT[1][0], LPM_I_SM_MAT[1][1]);
    ESP_LOGI(__func__," **** end inverse verification ****");

    // ESP_LOGI(__func__," **** begin inverse verification ****");
    // ESP_LOGI(__func__," **** (0,0) ****");
    // // std::cout << L_S  *LPM_I_SS + M  * LPM_I_SM.t();  
    // // std::cout<<" **** (0,1) ****" << "\n";
    // // std::cout << L_S  *LPM_I_SM + M  * LPM_I_MM;
    // // std::cout<<" **** (1,0) ****" << "\n";
    // // std::cout << M.t()*LPM_I_SS + L_M* LPM_I_SM.t();
    // // std::cout<<" **** (1,1) ****" << "\n";
    // // std::cout << M.t()*LPM_I_SM + L_M* LPM_I_MM;
    // ESP_LOGI(__func__," **** end inverse verification ****");
    // ESP_LOGI(__func__," **** end matrices verification 1 ****");
}