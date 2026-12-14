// dappWrapper.cpp
#include "dappWrapper.h"
#include "dapp.hpp"

// Weak references to globals defined in dapp_types.h (when linked in).
extern dapp_config_t myDAPP_config __attribute__((weak));
extern phaseCoil_config_t stator_conf __attribute__((weak));
extern phaseCoil_config_t mover_conf __attribute__((weak));
extern mLoad_config_t mLoad_conf __attribute__((weak));

static bool dapp_has_default_config(void) {
    return (&myDAPP_config != nullptr);
}

static bool dapp_has_default_stator(void) {
    return (&stator_conf != nullptr);
}

static bool dapp_has_default_mover(void) {
    return (&mover_conf != nullptr);
}

static bool dapp_has_default_mload(void) {
    return (&mLoad_conf != nullptr);
}

extern "C" {

mLoadHandle mLoad_create(void) {
    try {
        return new mLoad();
    } catch (...) {
        return nullptr;
    }
}

mLoadHandle mLoad_create_with_config(mLoadConfigHandle cfg) {
    if (cfg == nullptr) {
        return nullptr;
    }
    try {
        return new mLoad(cfg);
    } catch (...) {
        return nullptr;
    }
}

mLoadHandle mLoad_create_with_config_id(mLoadConfigHandle cfg, dappString id) {
    if (cfg == nullptr || id == nullptr) {
        return nullptr;
    }
    try {
        return new mLoad(cfg, id);
    } catch (...) {
        return nullptr;
    }
}

void mLoad_destroy(mLoadHandle obj) {
    delete static_cast<mLoad*>(obj);
}

void mLoad_set(mLoadHandle obj, mLoadConfigHandle cfg) {
    if (obj == nullptr || cfg == nullptr) {
        return;
    }
    static_cast<mLoad*>(obj)->set_mLoad(cfg);
}

void mLoad_set_id(mLoadHandle obj, mLoadConfigHandle cfg, dappString id) {
    if (obj == nullptr || cfg == nullptr || id == nullptr) {
        return;
    }
    static_cast<mLoad*>(obj)->set_mLoad(cfg, id);
}

void mLoad_get(mLoadHandle obj, mLoadConfigHandle cfg, dappString id) {
    if (obj == nullptr || cfg == nullptr || id == nullptr) {
        return;
    }
    static_cast<mLoad*>(obj)->get_mLoad(cfg, id);
}

void mLoad_set_state_vec(mLoadHandle obj, float acc, float vel, float pos) {
    if (obj == nullptr) {
        return;
    }
    static_cast<mLoad*>(obj)->set_stateVec(acc, vel, pos);
}

inductorHandle inductor_create(void) {
    try {
        return new inductor();
    } catch (...) {
        return nullptr;
    }
}

inductorHandle inductor_create_with_config(inductorConfigHandle cfg) {
    if (cfg == nullptr) {
        return nullptr;
    }
    try {
        return new inductor(cfg);
    } catch (...) {
        return nullptr;
    }
}

inductorHandle inductor_create_with_config_id(inductorConfigHandle cfg, dappString id) {
    if (cfg == nullptr || id == nullptr) {
        return nullptr;
    }
    try {
        return new inductor(cfg, id);
    } catch (...) {
        return nullptr;
    }
}

void inductor_destroy(inductorHandle obj) {
    delete static_cast<inductor*>(obj);
}

void inductor_set(inductorHandle obj, inductorConfigHandle cfg) {
    if (obj == nullptr || cfg == nullptr) {
        return;
    }
    static_cast<inductor*>(obj)->set_inductor(cfg);
}

void inductor_get(inductorHandle obj, inductorConfigHandle cfg) {
    if (obj == nullptr || cfg == nullptr) {
        return;
    }
    static_cast<inductor*>(obj)->get_inductor(cfg);
}

float inductor_update_i(inductorHandle obj, float* vs) {
    if (obj == nullptr || vs == nullptr) {
        return 0.0f;
    }
    return static_cast<inductor*>(obj)->update_I(vs);
}

float inductor_get_i_dot(inductorHandle obj, float* vs) {
    if (obj == nullptr || vs == nullptr) {
        return 0.0f;
    }
    return static_cast<inductor*>(obj)->get_I_dot(vs);
}

float inductor_v(inductorHandle obj, float* is_val) {
    if (obj == nullptr || is_val == nullptr) {
        return 0.0f;
    }
    return static_cast<inductor*>(obj)->v(is_val);
}

phaseCoilHandle phaseCoil_create(void) {
    try {
        return new phaseCoil();
    } catch (...) {
        return nullptr;
    }
}

phaseCoilHandle phaseCoil_create_with_config(phaseCoilConfigHandle cfg) {
    if (cfg == nullptr) {
        return nullptr;
    }
    try {
        return new phaseCoil(cfg);
    } catch (...) {
        return nullptr;
    }
}

phaseCoilHandle phaseCoil_create_with_config_id(phaseCoilConfigHandle cfg, dappString id) {
    if (cfg == nullptr || id == nullptr) {
        return nullptr;
    }
    try {
        return new phaseCoil(cfg, id);
    } catch (...) {
        return nullptr;
    }
}

void phaseCoil_destroy(phaseCoilHandle obj) {
    delete static_cast<phaseCoil*>(obj);
}

void phaseCoil_set(phaseCoilHandle obj, phaseCoilConfigHandle cfg) {
    if (obj == nullptr || cfg == nullptr) {
        return;
    }
    static_cast<phaseCoil*>(obj)->set_phaseCoil(cfg);
}

void phaseCoil_set_id(phaseCoilHandle obj, phaseCoilConfigHandle cfg, dappString id) {
    if (obj == nullptr || cfg == nullptr || id == nullptr) {
        return;
    }
    static_cast<phaseCoil*>(obj)->set_phaseCoil(cfg, id);
}

void phaseCoil_get(phaseCoilHandle obj, phaseCoilConfigHandle cfg) {
    if (obj == nullptr || cfg == nullptr) {
        return;
    }
    static_cast<phaseCoil*>(obj)->get_phaseCoil(cfg);
}

void phaseCoil_get_id(phaseCoilHandle obj, phaseCoilConfigHandle cfg, dappString id) {
    if (obj == nullptr || cfg == nullptr || id == nullptr) {
        return;
    }
    static_cast<phaseCoil*>(obj)->get_phaseCoil(cfg, id);
}

dappHandle dapp_create(void) {
    try {
        return new dapp();
    } catch (...) {
        return nullptr;
    }
}

dappHandle dapp_create_default(void) {
    if (!dapp_has_default_config()) {
        return dapp_create();
    }
    try {
        return new dapp(&myDAPP_config);
    } catch (...) {
        return nullptr;
    }
}

dappHandle dapp_create_with_config(dappConfigHandle cfg) {
    if (cfg == nullptr) {
        return nullptr;
    }
    try {
        return new dapp(cfg);
    } catch (...) {
        return nullptr;
    }
}

dappHandle dapp_create_with_config_id(dappConfigHandle cfg, dappString id) {
    if (cfg == nullptr || id == nullptr) {
        return nullptr;
    }
    try {
        return new dapp(cfg, id);
    } catch (...) {
        return nullptr;
    }
}

void dapp_destroy(dappHandle obj) {
    delete static_cast<dapp*>(obj);
}

void dapp_init(dappHandle obj, dappConfigHandle cfg) {
    if (obj == nullptr || cfg == nullptr) {
        return;
    }
    static_cast<dapp*>(obj)->init_DAPP(cfg);
}

dappConfigHandle dapp_get_default_config(void) {
    if (!dapp_has_default_config()) {
        return nullptr;
    }
    return static_cast<dappConfigHandle>(&myDAPP_config);
}

phaseCoilConfigHandle dapp_get_default_stator_config(void) {
    if (!dapp_has_default_stator()) {
        return nullptr;
    }
    return static_cast<phaseCoilConfigHandle>(&stator_conf);
}

phaseCoilConfigHandle dapp_get_default_mover_config(void) {
    if (!dapp_has_default_mover()) {
        return nullptr;
    }
    return static_cast<phaseCoilConfigHandle>(&mover_conf);
}

mLoadConfigHandle dapp_get_default_mload_config(void) {
    if (!dapp_has_default_mload()) {
        return nullptr;
    }
    return static_cast<mLoadConfigHandle>(&mLoad_conf);
}

void dapp_update_mat(dappHandle obj) {
    if (obj == nullptr) {
        return;
    }
    static_cast<dapp*>(obj)->update_MAT();
}

} // extern "C"
