// dappWrapper.h
#pragma once

#ifdef __cplusplus
#include "dapp.hpp"
extern "C" {
#endif

// Opaque handle to C++ dapp object for C translation units.
typedef void* dappHandle;
typedef void* mLoadHandle;
typedef void* inductorHandle;
typedef void* phaseCoilHandle;

// C-friendly aliases for configuration pointers.
#ifdef __cplusplus
typedef mLoad_config_t* mLoadConfigHandle;
typedef inductor_config_t* inductorConfigHandle;
typedef phaseCoil_config_t* phaseCoilConfigHandle;
typedef dapp_config_t* dappConfigHandle;
#else
typedef void* mLoadConfigHandle;
typedef void* inductorConfigHandle;
typedef void* phaseCoilConfigHandle;
typedef void* dappConfigHandle;
#endif

// C-friendly aliases for char* parameters used by C++ APIs.
typedef char* dappString;

// mLoad object wrappers.
mLoadHandle mLoad_create(void);
mLoadHandle mLoad_create_with_config(mLoadConfigHandle cfg);
mLoadHandle mLoad_create_with_config_id(mLoadConfigHandle cfg, dappString id);
void mLoad_destroy(mLoadHandle obj);
void mLoad_set(mLoadHandle obj, mLoadConfigHandle cfg);
void mLoad_set_id(mLoadHandle obj, mLoadConfigHandle cfg, dappString id);
void mLoad_get(mLoadHandle obj, mLoadConfigHandle cfg, dappString id);
void mLoad_set_state_vec(mLoadHandle obj, float acc, float vel, float pos);

// inductor object wrappers.
inductorHandle inductor_create(void);
inductorHandle inductor_create_with_config(inductorConfigHandle cfg);
inductorHandle inductor_create_with_config_id(inductorConfigHandle cfg, dappString id);
void inductor_destroy(inductorHandle obj);
void inductor_set(inductorHandle obj, inductorConfigHandle cfg);
void inductor_get(inductorHandle obj, inductorConfigHandle cfg);
float inductor_update_i(inductorHandle obj, float* vs);
float inductor_get_i_dot(inductorHandle obj, float* vs);
float inductor_v(inductorHandle obj, float* is_val);

// phaseCoil object wrappers.
phaseCoilHandle phaseCoil_create(void);
phaseCoilHandle phaseCoil_create_with_config(phaseCoilConfigHandle cfg);
phaseCoilHandle phaseCoil_create_with_config_id(phaseCoilConfigHandle cfg, dappString id);
void phaseCoil_destroy(phaseCoilHandle obj);
void phaseCoil_set(phaseCoilHandle obj, phaseCoilConfigHandle cfg);
void phaseCoil_set_id(phaseCoilHandle obj, phaseCoilConfigHandle cfg, dappString id);
void phaseCoil_get(phaseCoilHandle obj, phaseCoilConfigHandle cfg);
void phaseCoil_get_id(phaseCoilHandle obj, phaseCoilConfigHandle cfg, dappString id);

// Create/destroy a default dapp instance.
dappHandle dapp_create(void);
dappHandle dapp_create_default(void);
dappHandle dapp_create_with_config(dappConfigHandle cfg);
dappHandle dapp_create_with_config_id(dappConfigHandle cfg, dappString id);
void dapp_destroy(dappHandle obj);
void dapp_init(dappHandle obj, dappConfigHandle cfg);

// Access global default configs defined in dapp_types.h.
dappConfigHandle dapp_get_default_config(void);
phaseCoilConfigHandle dapp_get_default_stator_config(void);
phaseCoilConfigHandle dapp_get_default_mover_config(void);
mLoadConfigHandle dapp_get_default_mload_config(void);

// Call dapp::update_MAT() through a C ABI.
void dapp_update_mat(dappHandle obj);

#ifdef __cplusplus
}
#endif
