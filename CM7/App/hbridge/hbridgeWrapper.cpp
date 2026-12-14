// hbridgeWrapper.cpp
#include "hbridgeWrapper.h"
#include "hbridge.hpp"

extern "C" {

dLineHandle dLine_create(void) {
    try {
        return new dLine();
    } catch (...) {
        return nullptr;
    }
}

dLineHandle dLine_create_with_params(int nData, int nDelay) {
    try {
        return new dLine(nData, nDelay);
    } catch (...) {
        return nullptr;
    }
}

dLineHandle dLine_create_with_params_id(int nData, int nDelay, hbridgeString id) {
    if (id == nullptr) {
        return nullptr;
    }
    try {
        return new dLine(nData, nDelay, id);
    } catch (...) {
        return nullptr;
    }
}

void dLine_destroy(dLineHandle obj) {
    delete static_cast<dLine*>(obj);
}

float dLine_v(dLineHandle obj, float x) {
    if (obj == nullptr) {
        return 0.0f;
    }
    return static_cast<dLine*>(obj)->v(x);
}

mAvgHandle mAvg_create(void) {
    try {
        return new mAvg();
    } catch (...) {
        return nullptr;
    }
}

mAvgHandle mAvg_create_with_size(int nData) {
    try {
        return new mAvg(nData);
    } catch (...) {
        return nullptr;
    }
}

mAvgHandle mAvg_create_with_size_id(int nData, hbridgeString id) {
    if (id == nullptr) {
        return nullptr;
    }
    try {
        return new mAvg(nData, id);
    } catch (...) {
        return nullptr;
    }
}

void mAvg_destroy(mAvgHandle obj) {
    delete static_cast<mAvg*>(obj);
}

float mAvg_avg(mAvgHandle obj, float x) {
    if (obj == nullptr) {
        return 0.0f;
    }
    return static_cast<mAvg*>(obj)->avg(x);
}

float mAvg_sigma2(mAvgHandle obj) {
    if (obj == nullptr) {
        return 0.0f;
    }
    return static_cast<mAvg*>(obj)->sigma2();
}

iirHandle iir_create(void) {
    try {
        return new iir();
    } catch (...) {
        return nullptr;
    }
}

iirHandle iir_create_with_params(float alpha, float beta) {
    try {
        return new iir(alpha, beta);
    } catch (...) {
        return nullptr;
    }
}

iirHandle iir_create_with_params_id(float alpha, float beta, hbridgeString id) {
    if (id == nullptr) {
        return nullptr;
    }
    try {
        return new iir(alpha, beta, id);
    } catch (...) {
        return nullptr;
    }
}

void iir_destroy(iirHandle obj) {
    delete static_cast<iir*>(obj);
}

float iir_avg(iirHandle obj, float x) {
    if (obj == nullptr) {
        return 0.0f;
    }
    return static_cast<iir*>(obj)->avg(x);
}

float iir_sigma2(iirHandle obj) {
    if (obj == nullptr) {
        return 0.0f;
    }
    return static_cast<iir*>(obj)->sigma2();
}

soft_Handle soft_create(void) {
    try {
        return new soft_();
    } catch (...) {
        return nullptr;
    }
}

soft_Handle soft_create_with_steps(int n_step) {
    try {
        return new soft_(n_step);
    } catch (...) {
        return nullptr;
    }
}

soft_Handle soft_create_with_steps_id(int n_step, hbridgeString id) {
    if (id == nullptr) {
        return nullptr;
    }
    try {
        return new soft_(n_step, id);
    } catch (...) {
        return nullptr;
    }
}

void soft_destroy(soft_Handle obj) {
    delete static_cast<soft_*>(obj);
}

void soft_init(soft_Handle obj, int n_step) {
    if (obj == nullptr) {
        return;
    }
    static_cast<soft_*>(obj)->init_soft_(n_step);
}

float soft_rise(soft_Handle obj, float val) {
    if (obj == nullptr) {
        return 0.0f;
    }
    return static_cast<soft_*>(obj)->rise(val);
}

float soft_fall(soft_Handle obj, float val) {
    if (obj == nullptr) {
        return 0.0f;
    }
    return static_cast<soft_*>(obj)->fall(val);
}

void soft_reset(soft_Handle obj) {
    if (obj == nullptr) {
        return;
    }
    static_cast<soft_*>(obj)->reset();
}

PIDHandle PID_create(void) {
    try {
        return new PID();
    } catch (...) {
        return nullptr;
    }
}

PIDHandle PID_create_with_config(PIDConfigHandle cfg) {
    if (cfg == nullptr) {
        return nullptr;
    }
    try {
        return new PID(cfg);
    } catch (...) {
        return nullptr;
    }
}

PIDHandle PID_create_with_config_id(PIDConfigHandle cfg, hbridgeString id) {
    if (cfg == nullptr || id == nullptr) {
        return nullptr;
    }
    try {
        return new PID(cfg, id);
    } catch (...) {
        return nullptr;
    }
}

PIDHandle PID_create_with_params(float p, float i, float d, int n_data) {
    try {
        return new PID(p, i, d, n_data);
    } catch (...) {
        return nullptr;
    }
}

PIDHandle PID_create_with_params_id(float p, float i, float d, int n_data, hbridgeString id) {
    if (id == nullptr) {
        return nullptr;
    }
    try {
        return new PID(p, i, d, n_data, id);
    } catch (...) {
        return nullptr;
    }
}

void PID_destroy(PIDHandle obj) {
    delete static_cast<PID*>(obj);
}

void PID_set(PIDHandle obj, PIDConfigHandle cfg) {
    if (obj == nullptr || cfg == nullptr) {
        return;
    }
    static_cast<PID*>(obj)->set_PID(cfg);
}

float PID_v(PIDHandle obj, float err) {
    if (obj == nullptr) {
        return 0.0f;
    }
    return static_cast<PID*>(obj)->v(err);
}

HBridgeHandle HBridge_create(void) {
    try {
        return new HBridge();
    } catch (...) {
        return nullptr;
    }
}

HBridgeHandle HBridge_create_with_config(HBConfigHandle cfg) {
    if (cfg == nullptr) {
        return nullptr;
    }
    try {
        return new HBridge(cfg);
    } catch (...) {
        return nullptr;
    }
}

HBridgeHandle HBridge_create_with_config_id(HBConfigHandle cfg, hbridgeString id) {
    if (cfg == nullptr || id == nullptr) {
        return nullptr;
    }
    try {
        return new HBridge(cfg, id);
    } catch (...) {
        return nullptr;
    }
}

void HBridge_destroy(HBridgeHandle obj) {
    delete static_cast<HBridge*>(obj);
}

void HBridge_set(HBridgeHandle obj, HBConfigHandle cfg) {
    if (obj == nullptr || cfg == nullptr) {
        return;
    }
    static_cast<HBridge*>(obj)->set_hb(cfg);
}

uint8_t HBridge_setSW_I(HBridgeHandle obj, float v_ref) {
    if (obj == nullptr) {
        return 0;
    }
    return static_cast<HBridge*>(obj)->setSW_I(v_ref);
}

uint8_t HBridge_setSW_I_vh(HBridgeHandle obj, float v_ref, float v_hb) {
    if (obj == nullptr) {
        return 0;
    }
    return static_cast<HBridge*>(obj)->setSW_I(v_ref, v_hb);
}

uint8_t HBridge_setSW_I_vh_dv(HBridgeHandle obj, float v_ref, float v_hb, float dv_ref_dt) {
    if (obj == nullptr) {
        return 0;
    }
    return static_cast<HBridge*>(obj)->setSW_I_v1(v_ref, v_hb, dv_ref_dt);
}

uint8_t HBridge_setSW_I_vec(HBridgeHandle obj, float v_ref, float* v) {
    if (obj == nullptr || v == nullptr) {
        return 0;
    }
    return static_cast<HBridge*>(obj)->setSW_I(v_ref, v);
}

uint8_t HBridge_setSW_I_vec_dvdt(HBridgeHandle obj, float v_ref, float* v, float* dvdt) {
    if (obj == nullptr || v == nullptr || dvdt == nullptr) {
        return 0;
    }
    return static_cast<HBridge*>(obj)->setSW_I(v_ref, v, dvdt);
}

uint8_t HBridge_setSW_I_i(HBridgeHandle obj, float i_ref, float i, float didt, float v_ref) {
    if (obj == nullptr) {
        return 0;
    }
    return static_cast<HBridge*>(obj)->setSW_I(i_ref, i, didt, v_ref);
}

uint8_t HBridge_setSW_I_cal(HBridgeHandle obj, float v_ref, uint8_t mode) {
    if (obj == nullptr) {
        return 0;
    }
    return static_cast<HBridge*>(obj)->setSW_I_cal(v_ref, mode);
}

float HBridge_setVcmd(HBridgeHandle obj, float v_cmd) {
    if (obj == nullptr) {
        return 0.0f;
    }
    return static_cast<HBridge*>(obj)->setVcmd(v_cmd);
}

float HBridge_setDuty(HBridgeHandle obj, float v_ref) {
    if (obj == nullptr) {
        return 0.0f;
    }
    return static_cast<HBridge*>(obj)->setDuty(v_ref);
}

uint8_t HBridge_get_state(HBridgeHandle obj) {
    if (obj == nullptr) {
        return 0;
    }
    return static_cast<HBridge*>(obj)->state;
}

float HBridge_get_vs(HBridgeHandle obj) {
    if (obj == nullptr) {
        return 0.0f;
    }
    return static_cast<HBridge*>(obj)->VS;
}

} // extern "C"
