#ifndef AEROVM_SNAPSHOT_H
#define AEROVM_SNAPSHOT_H

#include "aerovm/vm.h"

#ifdef __cplusplus
extern "C" {
#endif

/* --- Pure-C VM snapshot export/import (AEVMSNP1 container, version 2) --- */
typedef bool (*aerovm_snapshot_save_fn)(void *user, uint8_t **out_data, size_t *out_len);
typedef bool (*aerovm_snapshot_load_fn)(void *user, const uint8_t *data, size_t len);
/* Register a named device-state codec stored in every AEVMSNP1 v2 snapshot. */
bool aerovm_snapshot_register(aerovm_machine_t *machine, const char *name, void *user,
                               aerovm_snapshot_save_fn save, aerovm_snapshot_load_fn load);
bool aerovm_snapshot_unregister(aerovm_machine_t *machine, const char *name);
bool aerovm_snapshot_register_platform_devices(aerovm_machine_t *machine, aerovm_plic_t *plic,
                                                aerovm_uart_t *uart, aerovm_clint_dev_t *clint,
                                                aerovm_rtc_t *rtc, aerovm_bochs_display_t *bochs,
                                                aerovm_framebuffer_t *fb);
uint8_t *aerovm_snapshot_export(aerovm_machine_t *machine, size_t *out_len);
bool aerovm_snapshot_import(aerovm_machine_t *machine, const uint8_t *data, size_t len);
bool aerovm_snapshot_save_file(aerovm_machine_t *machine, const char *path);
bool aerovm_snapshot_load_file(aerovm_machine_t *machine, const char *path);


#ifdef __cplusplus
}
#endif

#endif /* AEROVM_SNAPSHOT_H */
