/*
 * OC-RISC-V JNI FDT, PLIC & Platform Bridge (com.ocriscv.platform.NativePlatformBridge)
 *
 * Thin JNI bindings layered strictly over the public pure-C API (include/ocriscv.h).
 */
#ifndef OCRISCV_JNI_PLATFORM_H
#define OCRISCV_JNI_PLATFORM_H

#include <jni.h>

/* Thin JNI bindings onto the pure-C FDT builder and PLIC core. */
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_buildFdt(
    JNIEnv *env, jclass cls, jlong ramBase, jlong ramSize, jlong initrdStart, jlong initrdEnd,
    jstring bootargs, jint virtioBlkCount, jint flags, jlong framebufferBase,
    jint framebufferWidth, jint framebufferHeight, jint numHarts, jbyteArray rngSeed) {
    (void)cls;
    ocriscv_fdt_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.ram_base = (uint64_t)ramBase;
    cfg.ram_size = (uint64_t)ramSize;
    cfg.initrd_start = (uint64_t)initrdStart;
    cfg.initrd_end = (uint64_t)initrdEnd;
    cfg.virtio_blk_count = (int32_t)virtioBlkCount;
    cfg.flags = (uint32_t)flags;
    cfg.framebuffer_base = (uint64_t)framebufferBase;
    cfg.framebuffer_width = (uint32_t)framebufferWidth;
    cfg.framebuffer_height = (uint32_t)framebufferHeight;
    cfg.num_harts = (uint32_t)numHarts;
    const char *ba = NULL;
    if (bootargs != NULL) {
        ba = (*env)->GetStringUTFChars(env, bootargs, NULL);
        if (ba == NULL) return NULL;
        cfg.bootargs = ba;
    }
    uint8_t seed[64];
    if (rngSeed != NULL && (*env)->GetArrayLength(env, rngSeed) >= 64) {
        (*env)->GetByteArrayRegion(env, rngSeed, 0, 64, (jbyte *)seed);
        cfg.rng_seed = seed;
    }
    size_t len = 0U;
    uint8_t *blob = ocriscv_fdt_build(&cfg, &len);
    if (ba != NULL) (*env)->ReleaseStringUTFChars(env, bootargs, ba);
    if (blob == NULL || len == 0U || len > (size_t)INT32_MAX) {
        free(blob);
        return NULL;
    }
    jbyteArray out = (*env)->NewByteArray(env, (jsize)len);
    if (out != NULL) {
        (*env)->SetByteArrayRegion(env, out, 0, (jsize)len, (const jbyte *)blob);
    }
    free(blob);
    return out;
}

static ocriscv_plic_t *handle_to_plic(jlong handle) {
    return (ocriscv_plic_t *)(uintptr_t)handle;
}

JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicCreate(
    JNIEnv *env, jclass cls, jint numHarts) {
    (void)env; (void)cls;
    return (jlong)(uintptr_t)ocriscv_plic_create((int)numHarts);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicDestroy(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_plic_destroy(handle_to_plic(handle));
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicNumHarts(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jint)ocriscv_plic_num_harts(handle_to_plic(handle));
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicNumContexts(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jint)ocriscv_plic_num_contexts(handle_to_plic(handle));
}

JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicStateVersion(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jlong)ocriscv_plic_state_version(handle_to_plic(handle));
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicNoteAttach(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_plic_note_attach(handle_to_plic(handle));
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicSetIrqLevel(
    JNIEnv *env, jclass cls, jlong handle, jint irq, jboolean high) {
    (void)env; (void)cls;
    ocriscv_plic_set_irq_level(handle_to_plic(handle), (int)irq, high != JNI_FALSE);
}

JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicIsIrqPending(
    JNIEnv *env, jclass cls, jlong handle, jint irq) {
    (void)env; (void)cls;
    return ocriscv_plic_is_irq_pending(handle_to_plic(handle), (int)irq) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicIsIrqLevel(
    JNIEnv *env, jclass cls, jlong handle, jint irq) {
    (void)env; (void)cls;
    return ocriscv_plic_irq_level(handle_to_plic(handle), (int)irq) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicHasPendingForContext(
    JNIEnv *env, jclass cls, jlong handle, jint ctx) {
    (void)env; (void)cls;
    return ocriscv_plic_has_pending_for_context(handle_to_plic(handle), (int)ctx) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicPendingMipBits(
    JNIEnv *env, jclass cls, jlong handle, jint hart) {
    (void)env; (void)cls;
    return (jlong)ocriscv_plic_pending_mip_bits(handle_to_plic(handle), (int)hart);
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicRead8(
    JNIEnv *env, jclass cls, jlong handle, jlong offset) {
    (void)env; (void)cls;
    return (jint)ocriscv_plic_read8(handle_to_plic(handle), (uint64_t)offset);
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicRead16(
    JNIEnv *env, jclass cls, jlong handle, jlong offset) {
    (void)env; (void)cls;
    return (jint)ocriscv_plic_read16(handle_to_plic(handle), (uint64_t)offset);
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicRead32(
    JNIEnv *env, jclass cls, jlong handle, jlong offset) {
    (void)env; (void)cls;
    return (jint)ocriscv_plic_read32(handle_to_plic(handle), (uint64_t)offset);
}

JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicRead64(
    JNIEnv *env, jclass cls, jlong handle, jlong offset) {
    (void)env; (void)cls;
    return (jlong)ocriscv_plic_read64(handle_to_plic(handle), (uint64_t)offset);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicWrite8(
    JNIEnv *env, jclass cls, jlong handle, jlong offset, jint value) {
    (void)env; (void)cls;
    ocriscv_plic_write8(handle_to_plic(handle), (uint64_t)offset, (uint32_t)value);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicWrite16(
    JNIEnv *env, jclass cls, jlong handle, jlong offset, jint value) {
    (void)env; (void)cls;
    ocriscv_plic_write16(handle_to_plic(handle), (uint64_t)offset, (uint32_t)value);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicWrite32(
    JNIEnv *env, jclass cls, jlong handle, jlong offset, jint value) {
    (void)env; (void)cls;
    ocriscv_plic_write32(handle_to_plic(handle), (uint64_t)offset, (uint32_t)value);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicWrite64(
    JNIEnv *env, jclass cls, jlong handle, jlong offset, jlong value) {
    (void)env; (void)cls;
    ocriscv_plic_write64(handle_to_plic(handle), (uint64_t)offset, (uint64_t)value);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicReset(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_plic_reset(handle_to_plic(handle));
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicExportState(
    JNIEnv *env, jclass cls, jlong handle, jintArray priorities, jintArray enablesLo,
    jintArray enablesHi, jintArray thresholds, jlongArray irqBits) {
    (void)cls;
    ocriscv_plic_t *p = handle_to_plic(handle);
    if (p == NULL) return;
    uint32_t pri[64];
    uint64_t en[16];
    uint32_t th[16];
    uint64_t levels = 0ULL, pending = 0ULL, claimed = 0ULL;
    ocriscv_plic_export_state(p, pri, en, th, &levels, &pending, &claimed);
    if (priorities != NULL) {
        jsize n = (*env)->GetArrayLength(env, priorities);
        jint tmp[64];
        for (jsize i = 0; i < 64; ++i) tmp[i] = (jint)pri[i];
        jsize m = n < 64 ? n : 64;
        if (m > 0) (*env)->SetIntArrayRegion(env, priorities, 0, m, tmp);
    }
    if (enablesLo != NULL) {
        jsize n = (*env)->GetArrayLength(env, enablesLo);
        jint tmp[16];
        for (jsize i = 0; i < 16; ++i) tmp[i] = (i < 16) ? (jint)(uint32_t)en[i] : 0;
        jsize m = n < 16 ? n : 16;
        if (m > 0) (*env)->SetIntArrayRegion(env, enablesLo, 0, m, tmp);
    }
    if (enablesHi != NULL) {
        jsize n = (*env)->GetArrayLength(env, enablesHi);
        jint tmp[16];
        for (jsize i = 0; i < 16; ++i) tmp[i] = (i < 16) ? (jint)(uint32_t)(en[i] >> 32) : 0;
        jsize m = n < 16 ? n : 16;
        if (m > 0) (*env)->SetIntArrayRegion(env, enablesHi, 0, m, tmp);
    }
    if (thresholds != NULL) {
        jsize n = (*env)->GetArrayLength(env, thresholds);
        jint tmp[16];
        for (jsize i = 0; i < 16; ++i) tmp[i] = (jint)th[i];
        jsize m = n < 16 ? n : 16;
        if (m > 0) (*env)->SetIntArrayRegion(env, thresholds, 0, m, tmp);
    }
    if (irqBits != NULL && (*env)->GetArrayLength(env, irqBits) >= 3) {
        jlong bits[3] = { (jlong)levels, (jlong)pending, (jlong)claimed };
        (*env)->SetLongArrayRegion(env, irqBits, 0, 3, bits);
    }
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicImportState(
    JNIEnv *env, jclass cls, jlong handle, jintArray priorities, jintArray enablesLo,
    jintArray enablesHi, jintArray thresholds, jlong levels, jlong pending, jlong claimed) {
    (void)cls;
    ocriscv_plic_t *p = handle_to_plic(handle);
    if (p == NULL) return;
    uint32_t pri[64];
    uint64_t en[16];
    uint32_t th[16];
    memset(pri, 0, sizeof(pri));
    memset(en, 0, sizeof(en));
    memset(th, 0, sizeof(th));
    if (priorities != NULL) {
        jsize n = (*env)->GetArrayLength(env, priorities);
        jint tmp[64];
        jsize m = n < 64 ? n : 64;
        memset(tmp, 0, sizeof(tmp));
        if (m > 0) (*env)->GetIntArrayRegion(env, priorities, 0, m, tmp);
        for (jsize i = 0; i < 64; ++i) pri[i] = (uint32_t)tmp[i];
    }
    if (enablesLo != NULL) {
        jsize n = (*env)->GetArrayLength(env, enablesLo);
        jint tmp[16];
        jsize m = n < 16 ? n : 16;
        memset(tmp, 0, sizeof(tmp));
        if (m > 0) (*env)->GetIntArrayRegion(env, enablesLo, 0, m, tmp);
        for (jsize i = 0; i < 16; ++i) en[i] |= (uint64_t)(uint32_t)tmp[i];
    }
    if (enablesHi != NULL) {
        jsize n = (*env)->GetArrayLength(env, enablesHi);
        jint tmp[16];
        jsize m = n < 16 ? n : 16;
        memset(tmp, 0, sizeof(tmp));
        if (m > 0) (*env)->GetIntArrayRegion(env, enablesHi, 0, m, tmp);
        for (jsize i = 0; i < 16; ++i) en[i] |= ((uint64_t)(uint32_t)tmp[i]) << 32;
    }
    if (thresholds != NULL) {
        jsize n = (*env)->GetArrayLength(env, thresholds);
        jint tmp[16];
        jsize m = n < 16 ? n : 16;
        memset(tmp, 0, sizeof(tmp));
        if (m > 0) (*env)->GetIntArrayRegion(env, thresholds, 0, m, tmp);
        for (jsize i = 0; i < 16; ++i) th[i] = (uint32_t)tmp[i];
    }
    ocriscv_plic_import_state(p, pri, en, th, (uint64_t)levels, (uint64_t)pending, (uint64_t)claimed);
}

/* ============================================================================
 * Pure-C platform/host-services JNI bridge (com.ocriscv.platform.NativePlatformBridge)
 * ========================================================================== */
static char *npb_utf(JNIEnv *env, jstring js) {
    if (!js) return NULL;
    const char *u = (*env)->GetStringUTFChars(env, js, NULL);
    if (!u) return NULL;
    char *copy = (char *)malloc(strlen(u) + 1U);
    if (copy) memcpy(copy, u, strlen(u) + 1U);
    (*env)->ReleaseStringUTFChars(env, js, u);
    return copy;
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeVersion(JNIEnv *env, jclass cls) {
    (void)env; (void)cls; return 1;
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeDiskProbe(
        JNIEnv *env, jclass cls, jstring jpath, jlongArray jout) {
    (void)cls;
    char *path = npb_utf(env, jpath); if (!path) return -1;
    ocriscv_disk_image_info_t info;
    bool ok = ocriscv_disk_image_probe(path, &info);
    free(path);
    if (!ok) return -1;
    if (jout) {
        jlong vals[3];
        vals[0] = (jlong)info.virtual_size_bytes;
        vals[1] = info.exact_size ? 1 : 0;
        vals[2] = info.read_only ? 1 : 0;
        (*env)->SetLongArrayRegion(env, jout, 0, 3, vals);
    }
    return (jint)info.format;
}
JNIEXPORT jstring JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeDiskFormatName(
        JNIEnv *env, jclass cls, jint fmt) {
    (void)cls;
    const char *name = ocriscv_disk_image_format_name((ocriscv_disk_image_format_t)fmt);
    return (*env)->NewStringUTF(env, name ? name : "unknown");
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeDiskOpen(
        JNIEnv *env, jclass cls, jstring jpath, jboolean read_only) {
    (void)cls;
    char *path = npb_utf(env, jpath); if (!path) return 0;
    ocriscv_disk_image_format_t fmt = OCRISCV_DISK_IMG_UNKNOWN;
    ocriscv_block_backend_t *be = ocriscv_block_backend_open_image(path, read_only != 0, &fmt);
    free(path);
    return (jlong)(intptr_t)be;
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeDiskSize(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_block_backend_t *be = (ocriscv_block_backend_t *)(intptr_t)handle;
    return be ? (jlong)ocriscv_block_backend_size(be) : 0;
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeDiskRead(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jbyteArray dst, jint dst_off, jint len) {
    (void)cls;
    ocriscv_block_backend_t *be = (ocriscv_block_backend_t *)(intptr_t)handle;
    if (!be || !dst || dst_off < 0 || len < 0) return -1;
    jsize alen = (*env)->GetArrayLength(env, dst);
    if ((jlong)dst_off + len > alen) return -1;
    jbyte *buf = (*env)->GetByteArrayElements(env, dst, NULL);
    if (!buf) return -1;
    bool ok = ocriscv_block_backend_read(be, (uint64_t)offset, buf + dst_off, (size_t)len);
    (*env)->ReleaseByteArrayElements(env, dst, buf, 0);
    return ok ? len : -1;
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeDiskWrite(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jbyteArray src, jint src_off, jint len) {
    (void)cls;
    ocriscv_block_backend_t *be = (ocriscv_block_backend_t *)(intptr_t)handle;
    if (!be || !src || src_off < 0 || len < 0) return -1;
    jsize alen = (*env)->GetArrayLength(env, src);
    if ((jlong)src_off + len > alen) return -1;
    jbyte *buf = (*env)->GetByteArrayElements(env, src, NULL);
    if (!buf) return -1;
    bool ok = ocriscv_block_backend_write(be, (uint64_t)offset, buf + src_off, (size_t)len);
    (*env)->ReleaseByteArrayElements(env, src, buf, JNI_ABORT);
    return ok ? len : -1;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeDiskClose(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_block_backend_t *be = (ocriscv_block_backend_t *)(intptr_t)handle;
    if (be) ocriscv_block_backend_destroy(be);
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeIsoReadFile(
        JNIEnv *env, jclass cls, jstring jiso, jstring jfile, jint max_bytes) {
    (void)cls;
    char *iso = npb_utf(env, jiso), *file = npb_utf(env, jfile);
    if (!iso || !file) { free(iso); free(file); return NULL; }
    size_t len = 0;
    uint8_t *buf = ocriscv_iso9660_read_file(iso, file, &len);
    free(iso); free(file);
    if (!buf) return NULL;
    if (max_bytes > 0 && len > (size_t)max_bytes) len = (size_t)max_bytes;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)len);
    if (arr && len) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)len, (const jbyte *)buf);
    free(buf);
    return arr;
}
JNIEXPORT jobjectArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeIsoList(
        JNIEnv *env, jclass cls, jstring jiso, jstring jdir) {
    (void)cls;
    char *iso = npb_utf(env, jiso), *dir = npb_utf(env, jdir);
    if (!iso) { free(dir); return NULL; }
    ocriscv_iso_entry_t entries[256];
    int n = ocriscv_iso9660_list(iso, dir ? dir : "/", entries, 256);
    free(iso); free(dir);
    if (n < 0) return NULL;
    jclass str_cls = (*env)->FindClass(env, "java/lang/String");
    if (!str_cls) return NULL;
    jobjectArray out = (*env)->NewObjectArray(env, n, str_cls, NULL);
    if (!out) return NULL;
    for (int i = 0; i < n; ++i) {
        char line[400];
        snprintf(line, sizeof(line), "%c|%.360s|%u|%u", entries[i].is_dir ? 'd' : '-', entries[i].name,
                 entries[i].size, entries[i].lba);
        jstring s = (*env)->NewStringUTF(env, line);
        (*env)->SetObjectArrayElement(env, out, i, s);
        (*env)->DeleteLocalRef(env, s);
    }
    return out;
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeAdpcmEncodedSize(
        JNIEnv *env, jclass cls, jint samples, jint channels) {
    (void)env; (void)cls; return (jint)ocriscv_ima_adpcm_encoded_size(samples, channels);
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeAdpcmEncode(
        JNIEnv *env, jclass cls, jshortArray jpcm, jint pcm_offset, jint samples, jint channels) {
    (void)cls;
    int total = ocriscv_ima_adpcm_encoded_size(samples, channels);
    if (total <= 0 || !jpcm || pcm_offset < 0) return NULL;
    jsize plen = (*env)->GetArrayLength(env, jpcm);
    if ((jlong)pcm_offset + (jlong)samples * channels > plen) return NULL;
    jshort *pcm = (*env)->GetShortArrayElements(env, jpcm, NULL);
    if (!pcm) return NULL;
    uint8_t *out = (uint8_t *)malloc((size_t)total);
    int n = out ? ocriscv_ima_adpcm_encode_frame((const int16_t *)pcm, pcm_offset, samples, channels, out, total) : -1;
    (*env)->ReleaseShortArrayElements(env, jpcm, pcm, JNI_ABORT);
    if (n <= 0) { free(out); return NULL; }
    jbyteArray arr = (*env)->NewByteArray(env, n);
    if (arr) (*env)->SetByteArrayRegion(env, arr, 0, n, (const jbyte *)out);
    free(out);
    return arr;
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeAdpcmEncodeInto(
        JNIEnv *env, jclass cls, jshortArray jpcm, jint pcm_offset, jint samples, jint channels,
        jbyteArray jout, jint out_offset) {
    (void)cls;
    int total = ocriscv_ima_adpcm_encoded_size(samples, channels);
    if (total <= 0 || !jpcm || !jout || pcm_offset < 0 || out_offset < 0) return -1;
    jsize plen = (*env)->GetArrayLength(env, jpcm), olen = (*env)->GetArrayLength(env, jout);
    if ((jlong)pcm_offset + (jlong)samples * channels > plen || (jlong)out_offset + total > olen) return -1;
    jshort *pcm = (*env)->GetShortArrayElements(env, jpcm, NULL);
    if (!pcm) return -1;
    jbyte *out = (*env)->GetByteArrayElements(env, jout, NULL);
    if (!out) { (*env)->ReleaseShortArrayElements(env, jpcm, pcm, JNI_ABORT); return -1; }
    int n = ocriscv_ima_adpcm_encode_frame((const int16_t *)pcm, pcm_offset, samples, channels,
                                           (uint8_t *)out + out_offset, total);
    (*env)->ReleaseShortArrayElements(env, jpcm, pcm, JNI_ABORT);
    (*env)->ReleaseByteArrayElements(env, jout, out, 0);
    return n;
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeAdpcmDecode(
        JNIEnv *env, jclass cls, jbyteArray jin, jint in_off, jint in_len, jint samples, jint channels,
        jshortArray jout, jint out_offset) {
    (void)cls;
    int expected = ocriscv_ima_adpcm_encoded_size(samples, channels);
    if (expected <= 0 || !jin || !jout || in_off < 0 || in_len < expected || out_offset < 0) return -1;
    jsize ilen = (*env)->GetArrayLength(env, jin), olen = (*env)->GetArrayLength(env, jout);
    if ((jlong)in_off + in_len > ilen) return -1;
    if ((jlong)out_offset + (jlong)samples * channels > olen) return -1;
    jbyte *in = (*env)->GetByteArrayElements(env, jin, NULL);
    jshort *out = (*env)->GetShortArrayElements(env, jout, NULL);
    if (!in || !out) {
        if (in) (*env)->ReleaseByteArrayElements(env, jin, in, JNI_ABORT);
        if (out) (*env)->ReleaseShortArrayElements(env, jout, out, JNI_ABORT);
        return -1;
    }
    int n = ocriscv_ima_adpcm_decode_frame((const uint8_t *)in + in_off, in_len, samples, channels,
                                           (int16_t *)out + out_offset, samples * channels);
    (*env)->ReleaseByteArrayElements(env, jin, in, JNI_ABORT);
    (*env)->ReleaseShortArrayElements(env, jout, out, 0);
    return n;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePe32PlusInspect(
        JNIEnv *env, jclass cls, jbyteArray jdata) {
    (void)cls;
    if (!jdata) return NULL;
    jsize len = (*env)->GetArrayLength(env, jdata);
    jbyte *data = (*env)->GetByteArrayElements(env, jdata, NULL);
    if (!data) return NULL;
    ocriscv_pe32plus_info_t info;
    bool ok = ocriscv_pe32plus_inspect((const uint8_t *)data, (size_t)len, &info);
    (*env)->ReleaseByteArrayElements(env, jdata, data, JNI_ABORT);
    if (!ok) return NULL;
    jlong vals[8] = { (jlong)info.image_base, (jlong)info.entry_rva, (jlong)info.size_of_image,
                      (jlong)info.size_of_headers, (jlong)info.section_alignment, (jlong)info.subsystem,
                      (jlong)info.reloc_rva, (jlong)info.reloc_size };
    jlongArray out = (*env)->NewLongArray(env, 8);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, 8, vals);
    return out;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePe32PlusLoad(
        JNIEnv *env, jclass cls, jlong machine_handle, jbyteArray jdata, jlong load_addr) {
    (void)cls;
    if (!jdata) return NULL;
    ocriscv_machine_t *machine = (ocriscv_machine_t *)(uintptr_t)machine_handle;
    if (!machine) return NULL;
    jsize len = (*env)->GetArrayLength(env, jdata);
    jbyte *data = (*env)->GetByteArrayElements(env, jdata, NULL);
    if (!data) return NULL;
    ocriscv_pe_load_result_t lr;
    bool ok = ocriscv_pe32plus_load(machine, (const uint8_t *)data, (size_t)len, (uint64_t)load_addr, &lr);
    (*env)->ReleaseByteArrayElements(env, jdata, data, JNI_ABORT);
    if (!ok) return NULL;
    jlong vals[4] = { (jlong)lr.entry_pc, (jlong)lr.load_address, (jlong)lr.image_size, (jlong)lr.subsystem };
    jlongArray out = (*env)->NewLongArray(env, 4);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, 4, vals);
    return out;
}
JNIEXPORT jobjectArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFatList(
        JNIEnv *env, jclass cls, jlong handle, jstring jpath) {
    (void)cls;
    ocriscv_block_backend_t *be = (ocriscv_block_backend_t *)(intptr_t)handle;
    char *path = npb_utf(env, jpath);
    if (!be) { free(path); return NULL; }
    ocriscv_fat_fs_t *fs = ocriscv_fat_open_backend(be);
    if (!fs) { free(path); return NULL; }
    ocriscv_fat_entry_t ents[256];
    int n = ocriscv_fat_list(fs, path ? path : "/", ents, 256);
    free(path); ocriscv_fat_close(fs);
    if (n < 0) return NULL;
    jclass str_cls = (*env)->FindClass(env, "java/lang/String");
    if (!str_cls) return NULL;
    jobjectArray out = (*env)->NewObjectArray(env, n, str_cls, NULL);
    if (!out) return NULL;
    for (int i = 0; i < n; ++i) {
        char line[400];
        snprintf(line, sizeof(line), "%c|%.370s|%u", ents[i].directory ? 'd' : '-', ents[i].name, ents[i].size);
        jstring s = (*env)->NewStringUTF(env, line);
        (*env)->SetObjectArrayElement(env, out, i, s);
        (*env)->DeleteLocalRef(env, s);
    }
    return out;
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFatReadFile(
        JNIEnv *env, jclass cls, jlong handle, jstring jpath, jlong max_bytes) {
    (void)cls;
    ocriscv_block_backend_t *be = (ocriscv_block_backend_t *)(intptr_t)handle;
    char *path = npb_utf(env, jpath);
    if (!be || !path) { free(path); return NULL; }
    ocriscv_fat_fs_t *fs = ocriscv_fat_open_backend(be);
    if (!fs) { free(path); return NULL; }
    size_t len = 0;
    uint8_t *buf = ocriscv_fat_read_file(fs, path, (uint64_t)max_bytes, &len);
    free(path); ocriscv_fat_close(fs);
    if (!buf) return NULL;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)len);
    if (arr && len) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)len, (const jbyte *)buf);
    free(buf);
    return arr;
}
JNIEXPORT jobjectArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFirmwareScan(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls;
    ocriscv_block_backend_t *be = (ocriscv_block_backend_t *)(intptr_t)handle;
    if (!be) return NULL;
    ocriscv_firmware_scan_t sc;
    if (!ocriscv_firmware_scan_backend(be, &sc)) return NULL;
    jclass str_cls = (*env)->FindClass(env, "java/lang/String");
    if (!str_cls) return NULL;
    jobjectArray out = (*env)->NewObjectArray(env, sc.partition_count + 1, str_cls, NULL);
    if (!out) return NULL;
    char head[128];
    snprintf(head, sizeof(head), "flags|gpt=%d|mbr=%d|iso=%d|preferred=%d",
             sc.has_gpt ? 1 : 0, sc.has_mbr ? 1 : 0, sc.has_iso9660 ? 1 : 0, sc.preferred_esp);
    jstring hs = (*env)->NewStringUTF(env, head);
    (*env)->SetObjectArrayElement(env, out, 0, hs); (*env)->DeleteLocalRef(env, hs);
    for (int i = 0; i < sc.partition_count; ++i) {
        const ocriscv_firmware_partition_t *p = &sc.partitions[i];
        char line[256];
        snprintf(line, sizeof(line), "%d|%d|%llu|%llu|%llu|%llu|%d", p->number, p->scheme,
                 (unsigned long long)p->byte_offset, (unsigned long long)p->byte_length,
                 (unsigned long long)p->start_lba, (unsigned long long)p->lba_count, p->esp ? 1 : 0);
        jstring s = (*env)->NewStringUTF(env, line);
        (*env)->SetObjectArrayElement(env, out, i + 1, s); (*env)->DeleteLocalRef(env, s);
    }
    return out;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUefiLoadFromDisk(
        JNIEnv *env, jclass cls, jlong machine_handle, jlong disk_handle, jlong load_addr, jstring jpath) {
    (void)cls;
    ocriscv_machine_t *machine = (ocriscv_machine_t *)(uintptr_t)machine_handle;
    ocriscv_block_backend_t *be = (ocriscv_block_backend_t *)(intptr_t)disk_handle;
    char *path = npb_utf(env, jpath);
    if (!machine || !be) { free(path); return NULL; }
    ocriscv_uefi_boot_result_t br;
    bool ok = ocriscv_uefi_load_from_disk(machine, be, (uint64_t)load_addr, path, &br);
    free(path);
    if (!ok) return NULL;
    jlong vals[4] = { (jlong)br.entry_pc, (jlong)br.load_address, (jlong)br.image_size, (jlong)br.partition_scheme };
    jlongArray out = (*env)->NewLongArray(env, 4);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, 4, vals);
    return out;
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeSysconCreate(
        JNIEnv *env, jclass cls) {
    (void)env; (void)cls;
    return (jlong)(intptr_t)ocriscv_syscon_create();
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeSysconDestroy(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_syscon_destroy((ocriscv_syscon_t *)(intptr_t)handle);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeSysconRead(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width) {
    (void)env; (void)cls;
    ocriscv_syscon_t *s = (ocriscv_syscon_t *)(intptr_t)handle;
    ocriscv_device_t *d = ocriscv_syscon_device(s);
    if (!d || !d->ops || !d->ops->read) return 0;
    return (jlong)d->ops->read(d->ctx, (uint64_t)offset, (uint32_t)width);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeSysconWrite(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width, jlong value) {
    (void)env; (void)cls;
    ocriscv_syscon_t *s = (ocriscv_syscon_t *)(intptr_t)handle;
    ocriscv_device_t *d = ocriscv_syscon_device(s);
    if (d && d->ops && d->ops->write) d->ops->write(d->ctx, (uint64_t)offset, (uint32_t)width, (uint64_t)value);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeSysconReset(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_syscon_t *s = (ocriscv_syscon_t *)(intptr_t)handle;
    ocriscv_device_t *d = ocriscv_syscon_device(s);
    if (d && d->ops && d->ops->reset) d->ops->reset(d->ctx);
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeSysconAction(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jint)ocriscv_syscon_requested_action((const ocriscv_syscon_t *)(intptr_t)handle);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeSysconClear(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_syscon_clear_action((ocriscv_syscon_t *)(intptr_t)handle);
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeZlibCompress(
        JNIEnv *env, jclass cls, jbyteArray jsrc) {
    (void)cls;
    if (!jsrc) return NULL;
    jsize len = (*env)->GetArrayLength(env, jsrc);
    jbyte *src = (*env)->GetByteArrayElements(env, jsrc, NULL);
    if (!src) return NULL;
    size_t olen = 0;
    uint8_t *out = ocriscv_zlib_compress_stored(src, (size_t)len, &olen);
    (*env)->ReleaseByteArrayElements(env, jsrc, src, JNI_ABORT);
    if (!out) return NULL;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)olen);
    if (arr && olen) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)olen, (const jbyte *)out);
    free(out);
    return arr;
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeZlibDecompress(
        JNIEnv *env, jclass cls, jbyteArray jsrc, jint max_out) {
    (void)cls;
    if (!jsrc || max_out <= 0) return NULL;
    jsize len = (*env)->GetArrayLength(env, jsrc);
    jbyte *src = (*env)->GetByteArrayElements(env, jsrc, NULL);
    if (!src) return NULL;
    size_t olen = 0;
    uint8_t *out = ocriscv_zlib_decompress(src, (size_t)len, &olen, (size_t)max_out);
    (*env)->ReleaseByteArrayElements(env, jsrc, src, JNI_ABORT);
    if (!out) return NULL;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)olen);
    if (arr && olen) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)olen, (const jbyte *)out);
    free(out);
    return arr;
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeNvramEncode(
        JNIEnv *env, jclass cls, jint flash_size, jbyteArray jtags, jbyteArray jliterals) {
    (void)cls;
    if (!jtags || flash_size <= 0) return NULL;
    jsize tag_len = (*env)->GetArrayLength(env, jtags);
    jbyte *tags = (*env)->GetByteArrayElements(env, jtags, NULL);
    if (!tags) return NULL;
    jsize lit_len = jliterals ? (*env)->GetArrayLength(env, jliterals) : 0;
    jbyte *lits = jliterals ? (*env)->GetByteArrayElements(env, jliterals, NULL) : NULL;
    if (jliterals && !lits) {
        (*env)->ReleaseByteArrayElements(env, jtags, tags, JNI_ABORT);
        return NULL;
    }
    size_t olen = 0;
    uint8_t *out = ocriscv_uefi_nvram_encode_sparse((uint32_t)flash_size, 4096U,
        (const uint8_t *)tags, (size_t)tag_len, (const uint8_t *)lits, (size_t)lit_len, &olen);
    (*env)->ReleaseByteArrayElements(env, jtags, tags, JNI_ABORT);
    if (lits) (*env)->ReleaseByteArrayElements(env, jliterals, lits, JNI_ABORT);
    if (!out) return NULL;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)olen);
    if (arr && olen) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)olen, (const jbyte *)out);
    free(out);
    return arr;
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeNvramDecode(
        JNIEnv *env, jclass cls, jbyteArray jencoded, jint flash_size, jboolean require_fvh) {
    (void)cls;
    if (!jencoded || flash_size <= 0) return NULL;
    jsize len = (*env)->GetArrayLength(env, jencoded);
    jbyte *buf = (*env)->GetByteArrayElements(env, jencoded, NULL);
    if (!buf) return NULL;
    size_t olen = 0;
    uint8_t *out = ocriscv_uefi_nvram_decode_sparse((const uint8_t *)buf, (size_t)len,
        (uint32_t)flash_size, 4096U, require_fvh != 0, &olen);
    (*env)->ReleaseByteArrayElements(env, jencoded, buf, JNI_ABORT);
    if (!out) return NULL;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)olen);
    if (arr && olen) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)olen, (const jbyte *)out);
    free(out);
    return arr;
}
typedef struct npb_jblock {
    JNIEnv *env;
    jobject obj;
    jmethodID read_mid;
    jmethodID write_mid;
} npb_jblock_t;
static bool npb_jblock_read(void *user, uint64_t offset, void *dst, size_t len) {
    npb_jblock_t *b = (npb_jblock_t *)user;
    if (len == 0) return true;
    if (len > 0x7FFFFFFFU) return false;
    JNIEnv *env = b->env;
    if ((*env)->ExceptionCheck(env)) return false;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)len);
    if (!arr) return false;
    (*env)->CallVoidMethod(env, b->obj, b->read_mid, (jlong)offset, arr, 0, (jint)len);
    bool ok = !(*env)->ExceptionCheck(env);
    if (ok) {
        (*env)->GetByteArrayRegion(env, arr, 0, (jint)len, (jbyte *)dst);
        ok = !(*env)->ExceptionCheck(env);
    }
    (*env)->DeleteLocalRef(env, arr);
    return ok;
}
static bool npb_jblock_write(void *user, uint64_t offset, const void *src, size_t len) {
    npb_jblock_t *b = (npb_jblock_t *)user;
    if (len == 0) return true;
    if (len > 0x7FFFFFFFU) return false;
    JNIEnv *env = b->env;
    if ((*env)->ExceptionCheck(env)) return false;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)len);
    if (!arr) return false;
    (*env)->SetByteArrayRegion(env, arr, 0, (jint)len, (const jbyte *)src);
    if ((*env)->ExceptionCheck(env)) {
        (*env)->DeleteLocalRef(env, arr);
        return false;
    }
    (*env)->CallVoidMethod(env, b->obj, b->write_mid, (jlong)offset, arr, 0, (jint)len);
    bool ok = !(*env)->ExceptionCheck(env);
    (*env)->DeleteLocalRef(env, arr);
    return ok;
}
static jlongArray npb_gpt_result_array(JNIEnv *env, const ocriscv_gpt_repair_result_t *rr) {
    jlong vals[10] = { 1, rr->repaired ? 1 : 0, rr->recovered_primary_from_backup ? 1 : 0,
                       rr->updated_tables ? 1 : 0, rr->updated_protective_mbr ? 1 : 0,
                       rr->synthesized_protective_mbr ? 1 : 0, (jlong)rr->old_alternate_lba,
                       (jlong)rr->new_alternate_lba, (jlong)rr->new_last_usable_lba,
                       (jlong)rr->partition_entries };
    jlongArray out = (*env)->NewLongArray(env, 10);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, 10, vals);
    return out;
}
static bool npb_jblock_init(JNIEnv *env, jobject obj, npb_jblock_t *jb) {
    if (!obj || !jb) return false;
    jclass cls = (*env)->GetObjectClass(env, obj);
    if (!cls) return false;
    jmethodID read_mid = (*env)->GetMethodID(env, cls, "read", "(J[BII)V");
    if (!read_mid) { (*env)->ExceptionClear(env); (*env)->DeleteLocalRef(env, cls); return false; }
    jmethodID write_mid = (*env)->GetMethodID(env, cls, "write", "(J[BII)V");
    (*env)->DeleteLocalRef(env, cls);
    if (!write_mid) { (*env)->ExceptionClear(env); return false; }
    jb->env = env; jb->obj = obj; jb->read_mid = read_mid; jb->write_mid = write_mid;
    return true;
}
static bool npb_jbackend_setup(JNIEnv *env, jobject jbackend, jlong disk_bytes, jboolean read_only,
                               npb_jblock_t *jb, ocriscv_block_backend_t *be) {
    if (!jbackend || disk_bytes < 0 || !npb_jblock_init(env, jbackend, jb)) return false;
    memset(be, 0, sizeof(*be));
    be->user = jb; be->size_bytes = (uint64_t)disk_bytes; be->read_only = read_only != 0;
    be->read = npb_jblock_read; be->write = npb_jblock_write;
    return true;
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFatProbeBackend(
        JNIEnv *env, jclass cls, jobject jbackend, jlong disk_bytes, jboolean read_only) {
    (void)cls;
    if (disk_bytes < 512) return 0;
    npb_jblock_t jb; ocriscv_block_backend_t be;
    if (!npb_jbackend_setup(env, jbackend, disk_bytes, read_only, &jb, &be)) return -1;
    ocriscv_fat_fs_t *fs = ocriscv_fat_open_backend(&be);
    if ((*env)->ExceptionCheck(env)) { if (fs) ocriscv_fat_close(fs); return -1; }
    if (!fs) return 0;
    int type = ocriscv_fat_type(fs);
    ocriscv_fat_close(fs);
    return (jint)type;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFatStatBackend(
        JNIEnv *env, jclass cls, jobject jbackend, jlong disk_bytes, jboolean read_only, jstring jpath) {
    (void)cls;
    char *path = npb_utf(env, jpath);
    if (!path) return NULL;
    npb_jblock_t jb; ocriscv_block_backend_t be;
    if (!npb_jbackend_setup(env, jbackend, disk_bytes, read_only, &jb, &be)) { free(path); return NULL; }
    ocriscv_fat_fs_t *fs = ocriscv_fat_open_backend(&be);
    if ((*env)->ExceptionCheck(env)) { if (fs) ocriscv_fat_close(fs); free(path); return NULL; }
    if (!fs) { free(path); return NULL; }
    ocriscv_fat_entry_t e; memset(&e, 0, sizeof(e));
    bool found = ocriscv_fat_stat(fs, path, &e);
    ocriscv_fat_close(fs); free(path);
    if ((*env)->ExceptionCheck(env)) return NULL;
    jlong vals[5] = { 1, found ? 1 : 0, (found && e.directory) ? 1 : 0,
                      found ? (jlong)e.first_cluster : 0, found ? (jlong)e.size : 0 };
    jlongArray out = (*env)->NewLongArray(env, 5);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, 5, vals);
    return out;
}
JNIEXPORT jobjectArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFatListBackend(
        JNIEnv *env, jclass cls, jobject jbackend, jlong disk_bytes, jboolean read_only, jstring jpath) {
    (void)cls;
    char *path = npb_utf(env, jpath);
    if (!path) return NULL;
    npb_jblock_t jb; ocriscv_block_backend_t be;
    if (!npb_jbackend_setup(env, jbackend, disk_bytes, read_only, &jb, &be)) { free(path); return NULL; }
    ocriscv_fat_fs_t *fs = ocriscv_fat_open_backend(&be);
    if ((*env)->ExceptionCheck(env)) { if (fs) ocriscv_fat_close(fs); free(path); return NULL; }
    if (!fs) { free(path); return NULL; }
    const int cap = 4096;
    ocriscv_fat_entry_t *ents = (ocriscv_fat_entry_t *)malloc((size_t)cap * sizeof(*ents));
    int n = ents ? ocriscv_fat_list(fs, path, ents, cap) : -1;
    ocriscv_fat_close(fs); free(path);
    if ((*env)->ExceptionCheck(env)) { free(ents); return NULL; }
    if (n < 0) { free(ents); return NULL; }
    if (n > cap) n = cap;
    jclass str_cls = (*env)->FindClass(env, "java/lang/String");
    if (!str_cls) { free(ents); return NULL; }
    jobjectArray out = (*env)->NewObjectArray(env, n, str_cls, NULL);
    if (!out) { free(ents); return NULL; }
    for (int i = 0; i < n; ++i) {
        char line[400];
        snprintf(line, sizeof(line), "%c|%u|%u|%s", ents[i].directory ? 'd' : '-',
                 ents[i].first_cluster, ents[i].size, ents[i].name);
        jstring js = (*env)->NewStringUTF(env, line);
        if (!js) { free(ents); return NULL; }
        (*env)->SetObjectArrayElement(env, out, i, js);
        (*env)->DeleteLocalRef(env, js);
    }
    free(ents);
    return out;
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFatReadFileBackend(
        JNIEnv *env, jclass cls, jobject jbackend, jlong disk_bytes, jboolean read_only, jstring jpath,
        jlong max_bytes) {
    (void)cls;
    if (max_bytes < 0) return NULL;
    char *path = npb_utf(env, jpath);
    if (!path) return NULL;
    npb_jblock_t jb; ocriscv_block_backend_t be;
    if (!npb_jbackend_setup(env, jbackend, disk_bytes, read_only, &jb, &be)) { free(path); return NULL; }
    ocriscv_fat_fs_t *fs = ocriscv_fat_open_backend(&be);
    if ((*env)->ExceptionCheck(env)) { if (fs) ocriscv_fat_close(fs); free(path); return NULL; }
    if (!fs) { free(path); return NULL; }
    size_t len = 0;
    uint8_t *buf = ocriscv_fat_read_file(fs, path, (uint64_t)max_bytes, &len);
    ocriscv_fat_close(fs); free(path);
    if ((*env)->ExceptionCheck(env)) { free(buf); return NULL; }
    if (!buf) return NULL;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)len);
    if (arr && len) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)len, (const jbyte *)buf);
    free(buf);
    return arr;
}
JNIEXPORT jobjectArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFirmwareScanBackend(
        JNIEnv *env, jclass cls, jobject jbackend, jlong disk_bytes, jboolean read_only) {
    (void)cls;
    if (disk_bytes < 512) return NULL;
    npb_jblock_t jb; ocriscv_block_backend_t be;
    if (!npb_jbackend_setup(env, jbackend, disk_bytes, read_only, &jb, &be)) return NULL;
    ocriscv_firmware_scan_t sc;
    bool ok = ocriscv_firmware_scan_backend(&be, &sc);
    if ((*env)->ExceptionCheck(env)) return NULL;
    if (!ok) return NULL;
    jclass str_cls = (*env)->FindClass(env, "java/lang/String");
    if (!str_cls) return NULL;
    jobjectArray out = (*env)->NewObjectArray(env, sc.partition_count + 1, str_cls, NULL);
    if (!out) return NULL;
    char head[160];
    snprintf(head, sizeof(head), "F|%d|%d|%d|%d|%d|%d|%d|%d",
             sc.has_iso9660 ? 1 : 0, sc.has_gpt ? 1 : 0, sc.has_mbr ? 1 : 0,
             sc.eltorito_esp, sc.gpt_esp, sc.mbr_esp, sc.preferred_esp, sc.partition_count);
    jstring hs = (*env)->NewStringUTF(env, head);
    if (!hs) return NULL;
    (*env)->SetObjectArrayElement(env, out, 0, hs); (*env)->DeleteLocalRef(env, hs);
    static const char hx[] = "0123456789abcdef";
    for (int i = 0; i < sc.partition_count; ++i) {
        const ocriscv_firmware_partition_t *p = &sc.partitions[i];
        char guid[33];
        for (int k = 0; k < 16; ++k) { guid[k * 2] = hx[(p->unique_guid[k] >> 4) & 0xF]; guid[k * 2 + 1] = hx[p->unique_guid[k] & 0xF]; }
        guid[32] = 0;
        char line[512];
        snprintf(line, sizeof(line), "%d|%d|%llu|%llu|%u|%llu|%llu|%d|%s|%d",
                 p->number, p->scheme, (unsigned long long)p->start_lba, (unsigned long long)p->lba_count,
                 p->lba_size, (unsigned long long)p->byte_offset, (unsigned long long)p->byte_length,
                 p->esp ? 1 : 0, guid, p->mbr_signature);
        jstring js = (*env)->NewStringUTF(env, line);
        if (!js) return NULL;
        (*env)->SetObjectArrayElement(env, out, i + 1, js);
        (*env)->DeleteLocalRef(env, js);
    }
    return out;
}
typedef struct npb_pflash_obs_ctx {
    JNIEnv *env;
    jobject listener;
    jmethodID mode_mid;
    jmethodID bytes_mid;
    jmethodID fill_mid;
} npb_pflash_obs_ctx_t;
static void npb_pflash_obs_mode(void *user, bool array_mode) {
    npb_pflash_obs_ctx_t *c = (npb_pflash_obs_ctx_t *)user;
    if (!c || !c->listener || !c->mode_mid) return;
    (*c->env)->CallVoidMethod(c->env, c->listener, c->mode_mid, array_mode ? JNI_TRUE : JNI_FALSE);
}
static void npb_pflash_obs_bytes(void *user, uint64_t offset, const uint8_t *data, size_t len) {
    npb_pflash_obs_ctx_t *c = (npb_pflash_obs_ctx_t *)user;
    if (!c || !c->listener || !c->bytes_mid || !data || len == 0 || len > 0x7FFFFFFFU) return;
    JNIEnv *env = c->env;
    if ((*env)->ExceptionCheck(env)) return;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)len);
    if (!arr) return;
    (*env)->SetByteArrayRegion(env, arr, 0, (jsize)len, (const jbyte *)data);
    if (!(*env)->ExceptionCheck(env)) {
        (*env)->CallVoidMethod(env, c->listener, c->bytes_mid, (jint)offset, arr);
    }
    (*env)->DeleteLocalRef(env, arr);
}
static void npb_pflash_obs_fill(void *user, uint64_t offset, uint64_t len, uint8_t fill) {
    npb_pflash_obs_ctx_t *c = (npb_pflash_obs_ctx_t *)user;
    if (!c || !c->listener || !c->fill_mid) return;
    JNIEnv *env = c->env;
    if ((*env)->ExceptionCheck(env)) return;
    (*env)->CallVoidMethod(env, c->listener, c->fill_mid, (jint)offset, (jint)len, (jbyte)fill);
}
static bool npb_pflash_obs_init(JNIEnv *env, jobject listener, npb_pflash_obs_ctx_t *ctx,
                                ocriscv_pflash_observer_t *obs) {
    memset(ctx, 0, sizeof(*ctx));
    memset(obs, 0, sizeof(*obs));
    if (!listener) return true;
    jclass cls = (*env)->GetObjectClass(env, listener);
    if (!cls) return false;
    jmethodID mode_mid = (*env)->GetMethodID(env, cls, "onArrayModeChanged", "(Z)V");
    jmethodID bytes_mid = (*env)->GetMethodID(env, cls, "onBytesModified", "(I[B)V");
    jmethodID fill_mid = (*env)->GetMethodID(env, cls, "onRangeFilled", "(IIB)V");
    (*env)->DeleteLocalRef(env, cls);
    if (!mode_mid || !bytes_mid || !fill_mid) {
        (*env)->ExceptionClear(env);
        return false;
    }
    ctx->env = env; ctx->listener = listener;
    ctx->mode_mid = mode_mid; ctx->bytes_mid = bytes_mid; ctx->fill_mid = fill_mid;
    obs->user = ctx;
    obs->on_mode = npb_pflash_obs_mode;
    obs->on_bytes = npb_pflash_obs_bytes;
    obs->on_fill = npb_pflash_obs_fill;
    return true;
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashCreate(
        JNIEnv *env, jclass cls, jlong base_addr, jint size_bytes, jboolean read_only, jint initial_fill) {
    (void)env; (void)cls;
    return (jlong)(intptr_t)ocriscv_pflash_create(NULL, -1, (uint64_t)base_addr, (uint32_t)size_bytes,
                                                  read_only != 0, (uint8_t)(initial_fill & 0xFF));
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashDestroy(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_pflash_destroy((ocriscv_pflash_t *)(intptr_t)handle);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashRead(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width) {
    (void)env; (void)cls;
    ocriscv_pflash_t *pf = (ocriscv_pflash_t *)(intptr_t)handle;
    ocriscv_device_t *d = ocriscv_pflash_device(pf);
    if (!d || !d->ops || !d->ops->read) return 0;
    return (jlong)d->ops->read(d->ctx, (uint64_t)offset, (uint32_t)width);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashWrite(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width, jlong value, jobject jlistener) {
    (void)cls;
    ocriscv_pflash_t *pf = (ocriscv_pflash_t *)(intptr_t)handle;
    if (!pf) return;
    npb_pflash_obs_ctx_t ctx; ocriscv_pflash_observer_t obs;
    bool obs_ok = npb_pflash_obs_init(env, jlistener, &ctx, &obs);
    if (jlistener && !obs_ok) return;
    if (jlistener) ocriscv_pflash_set_observer(pf, &obs);
    ocriscv_device_t *d = ocriscv_pflash_device(pf);
    if (d && d->ops && d->ops->write) d->ops->write(d->ctx, (uint64_t)offset, (uint32_t)width, (uint64_t)value);
    ocriscv_pflash_set_observer(pf, NULL);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashReset(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_device_t *d = ocriscv_pflash_device((ocriscv_pflash_t *)(intptr_t)handle);
    if (d && d->ops && d->ops->reset) d->ops->reset(d->ctx);
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashIsArrayMode(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return ocriscv_pflash_is_array_mode((const ocriscv_pflash_t *)(intptr_t)handle) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashCfiMode(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jint)ocriscv_pflash_cfi_mode((const ocriscv_pflash_t *)(intptr_t)handle);
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashStatusRegister(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jint)ocriscv_pflash_status_register((const ocriscv_pflash_t *)(intptr_t)handle);
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashIsDirty(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return ocriscv_pflash_is_dirty((const ocriscv_pflash_t *)(intptr_t)handle) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashLastDirtyNanos(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jlong)ocriscv_pflash_last_dirty_ns((const ocriscv_pflash_t *)(intptr_t)handle);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashDirtyGeneration(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jlong)ocriscv_pflash_dirty_generation((const ocriscv_pflash_t *)(intptr_t)handle);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashClearDirty(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_pflash_clear_dirty((ocriscv_pflash_t *)(intptr_t)handle);
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashClearDirtyIfGenerationMatches(
        JNIEnv *env, jclass cls, jlong handle, jlong generation) {
    (void)env; (void)cls;
    return ocriscv_pflash_clear_dirty_if_generation_matches((ocriscv_pflash_t *)(intptr_t)handle,
                                                             (uint64_t)generation) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashMarkDirty(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_pflash_mark_dirty((ocriscv_pflash_t *)(intptr_t)handle);
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashAllocatedPageCount(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jint)ocriscv_pflash_allocated_page_count((const ocriscv_pflash_t *)(intptr_t)handle);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashCrc32(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jlong)(uint64_t)ocriscv_pflash_crc32((ocriscv_pflash_t *)(intptr_t)handle);
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashIsPageUniform(
        JNIEnv *env, jclass cls, jlong handle, jint page_index) {
    (void)env; (void)cls;
    bool allocated = false;
    if (!ocriscv_pflash_get_page((const ocriscv_pflash_t *)(intptr_t)handle, (uint32_t)page_index, NULL, NULL, &allocated)) return JNI_FALSE;
    return allocated ? JNI_FALSE : JNI_TRUE;
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashClassifyPage(
        JNIEnv *env, jclass cls, jlong handle, jint page_index) {
    (void)env; (void)cls;
    return (jint)ocriscv_pflash_classify_page((const ocriscv_pflash_t *)(intptr_t)handle, (uint32_t)page_index);
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashReadRaw(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jbyteArray jdst, jint dst_off, jint len) {
    (void)cls;
    ocriscv_pflash_t *pf = (ocriscv_pflash_t *)(intptr_t)handle;
    if (!pf || !jdst || dst_off < 0 || len < 0) return JNI_FALSE;
    jsize alen = (*env)->GetArrayLength(env, jdst);
    if ((jlong)dst_off + len > alen) return JNI_FALSE;
    if (len == 0) return JNI_TRUE;
    jbyte *dst = (*env)->GetByteArrayElements(env, jdst, NULL);
    if (!dst) return JNI_FALSE;
    bool ok = ocriscv_pflash_read_raw(pf, (uint64_t)offset, dst + dst_off, (size_t)len);
    (*env)->ReleaseByteArrayElements(env, jdst, dst, ok ? 0 : JNI_ABORT);
    return ok ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashPageMeta(
        JNIEnv *env, jclass cls, jlong handle, jbyteArray jfills, jbyteArray jalloc) {
    (void)cls;
    ocriscv_pflash_t *pf = (ocriscv_pflash_t *)(intptr_t)handle;
    if (!pf || !jfills || !jalloc) return JNI_FALSE;
    uint32_t pages = ocriscv_pflash_size(pf) >> 12;
    if ((uint32_t)(*env)->GetArrayLength(env, jfills) < pages ||
        (uint32_t)(*env)->GetArrayLength(env, jalloc) < pages) return JNI_FALSE;
    jbyte *fills = (*env)->GetByteArrayElements(env, jfills, NULL);
    jbyte *alloc = (*env)->GetByteArrayElements(env, jalloc, NULL);
    if (!fills || !alloc) {
        if (fills) (*env)->ReleaseByteArrayElements(env, jfills, fills, JNI_ABORT);
        if (alloc) (*env)->ReleaseByteArrayElements(env, jalloc, alloc, JNI_ABORT);
        return JNI_FALSE;
    }
    for (uint32_t p = 0; p < pages; ++p) {
        uint8_t fill = 0; bool a = false;
        if (!ocriscv_pflash_get_page(pf, p, NULL, &fill, &a)) { fills[p] = 0; alloc[p] = 0; continue; }
        fills[p] = (jbyte)fill;
        alloc[p] = a ? 1 : 0;
    }
    (*env)->ReleaseByteArrayElements(env, jfills, fills, 0);
    (*env)->ReleaseByteArrayElements(env, jalloc, alloc, 0);
    return JNI_TRUE;
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashImportSparse(
        JNIEnv *env, jclass cls, jlong handle, jobjectArray jpages, jbyteArray jfills,
        jboolean clear_dirty, jboolean allow_read_only, jobject jlistener) {
    (void)cls;
    ocriscv_pflash_t *pf = (ocriscv_pflash_t *)(intptr_t)handle;
    if (!pf || !jpages || !jfills) return JNI_FALSE;
    uint32_t pages = ocriscv_pflash_size(pf) >> 12;
    if ((uint32_t)(*env)->GetArrayLength(env, jpages) != pages ||
        (uint32_t)(*env)->GetArrayLength(env, jfills) != pages) return JNI_FALSE;
    if ((*env)->EnsureLocalCapacity(env, (jint)(pages + 64)) != 0) return JNI_FALSE;
    const uint8_t **ptrs = (const uint8_t **)calloc(pages, sizeof(*ptrs));
    jbyte **elems = (jbyte **)calloc(pages, sizeof(*elems));
    jbyteArray *refs = (jbyteArray *)calloc(pages, sizeof(*refs));
    if (!ptrs || !elems || !refs) { free(ptrs); free(elems); free(refs); return JNI_FALSE; }
    bool ok = true;
    for (uint32_t p = 0; p < pages && ok; ++p) {
        jobject page = (*env)->GetObjectArrayElement(env, jpages, (jsize)p);
        if (!page) continue;
        if ((*env)->ExceptionCheck(env)) { ok = false; break; }
        jbyteArray arr = (jbyteArray)page;
        refs[p] = arr;
        if ((*env)->GetArrayLength(env, arr) != 4096) { ok = false; break; }
        elems[p] = (*env)->GetByteArrayElements(env, arr, NULL);
        if (!elems[p]) { ok = false; break; }
        ptrs[p] = (const uint8_t *)elems[p];
    }
    jbyte *fills = ok ? (*env)->GetByteArrayElements(env, jfills, NULL) : NULL;
    if (ok && !fills) ok = false;
    npb_pflash_obs_ctx_t ctx; ocriscv_pflash_observer_t obs;
    if (ok && jlistener && !npb_pflash_obs_init(env, jlistener, &ctx, &obs)) ok = false;
    if (ok) {
        if (jlistener) ocriscv_pflash_set_observer(pf, &obs);
        ok = ocriscv_pflash_import_sparse(pf, pages, ptrs, (const uint8_t *)fills,
                                          clear_dirty != 0, allow_read_only != 0);
        if (jlistener) ocriscv_pflash_set_observer(pf, NULL);
    }
    if (fills) (*env)->ReleaseByteArrayElements(env, jfills, fills, JNI_ABORT);
    for (uint32_t p = 0; p < pages; ++p) {
        if (elems[p]) (*env)->ReleaseByteArrayElements(env, refs[p], elems[p], JNI_ABORT);
        if (refs[p]) (*env)->DeleteLocalRef(env, refs[p]);
    }
    free(ptrs); free(elems); free(refs);
    return ok ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashGetState(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls;
    ocriscv_pflash_t *pf = (ocriscv_pflash_t *)(intptr_t)handle;
    if (!pf) return NULL;
    ocriscv_pflash_state_t st;
    ocriscv_pflash_export_state(pf, &st);
    jlong vals[8 + OCRISCV_PFLASH_WBUF_WORDS * 3];
    memset(vals, 0, sizeof(vals));
    vals[0] = st.mode; vals[1] = st.wcycle; vals[2] = st.active_cmd; vals[3] = st.status;
    vals[4] = st.wbuf_remaining; vals[5] = st.wbuf_count; vals[6] = st.dirty ? 1 : 0;
    for (uint32_t i = 0; i < OCRISCV_PFLASH_WBUF_WORDS; ++i) {
        vals[8 + i] = (jlong)st.wbuf_offsets[i];
        vals[8 + OCRISCV_PFLASH_WBUF_WORDS + i] = (jlong)st.wbuf_values[i];
        vals[8 + OCRISCV_PFLASH_WBUF_WORDS * 2 + i] = (jlong)st.wbuf_widths[i];
    }
    jsize n = (jsize)(8 + OCRISCV_PFLASH_WBUF_WORDS * 3);
    jlongArray out = (*env)->NewLongArray(env, n);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, n, vals);
    return out;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashSetState(
        JNIEnv *env, jclass cls, jlong handle, jlongArray jstate) {
    (void)cls;
    ocriscv_pflash_t *pf = (ocriscv_pflash_t *)(intptr_t)handle;
    if (!pf || !jstate) return;
    jsize n = (jsize)(8 + OCRISCV_PFLASH_WBUF_WORDS * 3);
    if ((*env)->GetArrayLength(env, jstate) < n) return;
    jlong *v = (jlong *)malloc(sizeof(jlong) * (size_t)n);
    if (!v) return;
    (*env)->GetLongArrayRegion(env, jstate, 0, n, v);
    ocriscv_pflash_state_t st;
    memset(&st, 0, sizeof(st));
    st.mode = (uint32_t)v[0]; st.wcycle = (uint32_t)v[1]; st.active_cmd = (uint32_t)v[2];
    st.status = (uint32_t)v[3]; st.wbuf_remaining = (int32_t)v[4]; st.wbuf_count = (int32_t)v[5];
    st.dirty = v[6] != 0;
    for (uint32_t i = 0; i < OCRISCV_PFLASH_WBUF_WORDS; ++i) {
        st.wbuf_offsets[i] = (uint64_t)v[8 + i];
        st.wbuf_values[i] = (uint64_t)v[8 + OCRISCV_PFLASH_WBUF_WORDS + i];
        st.wbuf_widths[i] = (uint8_t)v[8 + OCRISCV_PFLASH_WBUF_WORDS * 2 + i];
    }
    free(v);
    ocriscv_pflash_import_state(pf, &st);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBochsCreate(
        JNIEnv *env, jclass cls, jint preferred_w, jint preferred_h) {
    (void)env; (void)cls;
    return (jlong)(intptr_t)ocriscv_bochs_display_create_standalone(preferred_w, preferred_h);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBochsDestroy(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_bochs_display_destroy((ocriscv_bochs_display_t *)(intptr_t)handle);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBochsMmioRead(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width) {
    (void)env; (void)cls;
    return (jlong)ocriscv_bochs_display_mmio_read((ocriscv_bochs_display_t *)(intptr_t)handle,
                                                  (uint64_t)offset, (uint32_t)width);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBochsMmioWrite(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width, jlong value) {
    (void)env; (void)cls;
    ocriscv_bochs_display_mmio_write((ocriscv_bochs_display_t *)(intptr_t)handle, (uint64_t)offset,
                                     (uint32_t)width, (uint64_t)value);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBochsSetPreferredResolution(
        JNIEnv *env, jclass cls, jlong handle, jint width, jint height) {
    (void)env; (void)cls;
    ocriscv_bochs_display_set_preferred_resolution((ocriscv_bochs_display_t *)(intptr_t)handle, width, height);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBochsReset(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_bochs_display_reset_registers((ocriscv_bochs_display_t *)(intptr_t)handle);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBochsSetOsModeSet(
        JNIEnv *env, jclass cls, jlong handle, jboolean set) {
    (void)env; (void)cls;
    ocriscv_bochs_display_set_os_mode_set((ocriscv_bochs_display_t *)(intptr_t)handle, set != 0);
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBochsCopyEdid(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls;
    uint8_t edid[128];
    ocriscv_bochs_display_copy_edid((const ocriscv_bochs_display_t *)(intptr_t)handle, edid);
    jbyteArray out = (*env)->NewByteArray(env, 128);
    if (out) (*env)->SetByteArrayRegion(env, out, 0, 128, (const jbyte *)edid);
    return out;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBochsGetState(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls;
    ocriscv_bochs_display_t *b = (ocriscv_bochs_display_t *)(intptr_t)handle;
    if (!b) return NULL;
    ocriscv_bochs_state_t st;
    ocriscv_bochs_display_get_state(b, &st);
    jlong vals[16] = { st.preferred_w, st.preferred_h, st.vbe_id, st.vbe_xres, st.vbe_yres, st.vbe_bpp,
                       st.vbe_enable, st.vbe_bank, st.virt_w, st.virt_h, st.x_off, st.y_off,
                       st.unblanked ? 1 : 0, (jlong)st.qext_endian, st.mode_set_count, st.os_mode_set ? 1 : 0 };
    jlongArray out = (*env)->NewLongArray(env, 16);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, 16, vals);
    return out;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBochsSetState(
        JNIEnv *env, jclass cls, jlong handle, jlongArray jstate) {
    (void)cls;
    ocriscv_bochs_display_t *b = (ocriscv_bochs_display_t *)(intptr_t)handle;
    if (!b || !jstate || (*env)->GetArrayLength(env, jstate) < 16) return;
    jlong v[16];
    (*env)->GetLongArrayRegion(env, jstate, 0, 16, v);
    ocriscv_bochs_state_t st;
    st.preferred_w = (int)v[0]; st.preferred_h = (int)v[1]; st.vbe_id = (int)v[2];
    st.vbe_xres = (int)v[3]; st.vbe_yres = (int)v[4]; st.vbe_bpp = (int)v[5];
    st.vbe_enable = (int)v[6]; st.vbe_bank = (int)v[7]; st.virt_w = (int)v[8]; st.virt_h = (int)v[9];
    st.x_off = (int)v[10]; st.y_off = (int)v[11]; st.unblanked = (int)v[12];
    st.qext_endian = (uint32_t)v[13]; st.mode_set_count = (int)v[14]; st.os_mode_set = v[15] != 0;
    ocriscv_bochs_display_set_state(b, &st);
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeGptRepairBackend(
        JNIEnv *env, jclass cls, jobject jbackend, jlong disk_bytes, jboolean read_only, jlong source_size) {
    (void)cls;
    if (!jbackend || disk_bytes < 0 || source_size < 0) return NULL;
    jclass jcls = (*env)->GetObjectClass(env, jbackend);
    if (!jcls) return NULL;
    jmethodID read_mid = (*env)->GetMethodID(env, jcls, "read", "(J[BII)V");
    if (!read_mid) { (*env)->ExceptionClear(env); (*env)->DeleteLocalRef(env, jcls); return NULL; }
    jmethodID write_mid = (*env)->GetMethodID(env, jcls, "write", "(J[BII)V");
    (*env)->DeleteLocalRef(env, jcls);
    if (!write_mid) { (*env)->ExceptionClear(env); return NULL; }
    npb_jblock_t jb = { env, jbackend, read_mid, write_mid };
    ocriscv_block_backend_t be;
    memset(&be, 0, sizeof(be));
    be.user = &jb;
    be.size_bytes = (uint64_t)disk_bytes;
    be.read_only = read_only != 0;
    be.read = npb_jblock_read;
    be.write = npb_jblock_write;
    ocriscv_gpt_repair_result_t rr;
    bool ok = ocriscv_gpt_repair_after_download(&be, (uint64_t)source_size, &rr);
    if ((*env)->ExceptionCheck(env)) return NULL;
    if (!ok) return NULL;
    return npb_gpt_result_array(env, &rr);
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeGptAutoHealBackend(
        JNIEnv *env, jclass cls, jobject jbackend, jlong disk_bytes, jboolean read_only) {
    (void)cls;
    if (!jbackend || disk_bytes < 0) return NULL;
    jclass jcls = (*env)->GetObjectClass(env, jbackend);
    if (!jcls) return NULL;
    jmethodID read_mid = (*env)->GetMethodID(env, jcls, "read", "(J[BII)V");
    if (!read_mid) { (*env)->ExceptionClear(env); (*env)->DeleteLocalRef(env, jcls); return NULL; }
    jmethodID write_mid = (*env)->GetMethodID(env, jcls, "write", "(J[BII)V");
    (*env)->DeleteLocalRef(env, jcls);
    if (!write_mid) { (*env)->ExceptionClear(env); return NULL; }
    npb_jblock_t jb = { env, jbackend, read_mid, write_mid };
    ocriscv_block_backend_t be;
    memset(&be, 0, sizeof(be));
    be.user = &jb;
    be.size_bytes = (uint64_t)disk_bytes;
    be.read_only = read_only != 0;
    be.read = npb_jblock_read;
    be.write = npb_jblock_write;
    ocriscv_gpt_repair_result_t rr;
    bool ok = ocriscv_gpt_auto_heal_on_open(&be, &rr);
    if ((*env)->ExceptionCheck(env)) return NULL;
    if (!ok) return NULL;
    return npb_gpt_result_array(env, &rr);
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBootLinux(
        JNIEnv *env, jclass cls, jlong machine_handle, jbyteArray jkernel, jbyteArray jinitrd,
        jstring jbootargs, jint virtio_blk_count, jint fdt_flags, jlong framebuffer_base,
        jint framebuffer_width, jint framebuffer_height, jint num_harts, jbyteArray jrng_seed) {
    (void)cls;
    ocriscv_machine_t *machine = (ocriscv_machine_t *)(uintptr_t)machine_handle;
    if (!machine || !jkernel) return NULL;
    jsize klen = (*env)->GetArrayLength(env, jkernel);
    if (klen <= 0) return NULL;
    jbyte *kbuf = (*env)->GetByteArrayElements(env, jkernel, NULL);
    if (!kbuf) return NULL;
    jbyte *ibuf = NULL;
    jsize ilen = 0;
    if (jinitrd) {
        ilen = (*env)->GetArrayLength(env, jinitrd);
        if (ilen > 0) {
            ibuf = (*env)->GetByteArrayElements(env, jinitrd, NULL);
            if (!ibuf) {
                (*env)->ReleaseByteArrayElements(env, jkernel, kbuf, JNI_ABORT);
                return NULL;
            }
        }
    }
    const char *bootargs = NULL;
    if (jbootargs) bootargs = (*env)->GetStringUTFChars(env, jbootargs, NULL);
    uint8_t seed[64];
    bool has_seed = false;
    if (jrng_seed && (*env)->GetArrayLength(env, jrng_seed) >= 64) {
        (*env)->GetByteArrayRegion(env, jrng_seed, 0, 64, (jbyte *)seed);
        has_seed = true;
    }
    ocriscv_linux_boot_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.kernel = (const void *)kbuf;
    cfg.kernel_len = (size_t)klen;
    cfg.initrd = (const void *)ibuf;
    cfg.initrd_len = (size_t)ilen;
    cfg.bootargs = bootargs;
    cfg.virtio_blk_count = (int32_t)virtio_blk_count;
    cfg.fdt_flags = (uint32_t)fdt_flags;
    cfg.framebuffer_base = (uint64_t)framebuffer_base;
    cfg.framebuffer_width = (uint32_t)framebuffer_width;
    cfg.framebuffer_height = (uint32_t)framebuffer_height;
    cfg.num_harts = (uint32_t)num_harts;
    cfg.clear_ram = true;
    cfg.rng_seed = has_seed ? seed : NULL;
    ocriscv_linux_boot_result_t out;
    memset(&out, 0, sizeof(out));
    bool ok = ocriscv_boot_linux_image(machine, 0U, &cfg, &out);
    if (bootargs) (*env)->ReleaseStringUTFChars(env, jbootargs, bootargs);
    if (ibuf) (*env)->ReleaseByteArrayElements(env, jinitrd, ibuf, JNI_ABORT);
    (*env)->ReleaseByteArrayElements(env, jkernel, kbuf, JNI_ABORT);
    if (!ok) return NULL;
    jlong vals[5] = { (jlong)out.entry_pc, (jlong)out.dtb_addr, (jlong)out.initrd_start,
                      (jlong)out.initrd_end, (jlong)out.kernel_end };
    jlongArray arr = (*env)->NewLongArray(env, 5);
    if (arr) (*env)->SetLongArrayRegion(env, arr, 0, 5, vals);
    return arr;
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeTerminalCreate(
        JNIEnv *env, jclass cls, jint width, jint height) {
    (void)env; (void)cls;
    return (jlong)(intptr_t)ocriscv_terminal_create(width, height);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeTerminalDestroy(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_terminal_destroy((ocriscv_terminal_t *)(intptr_t)handle);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeTerminalReset(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_terminal_reset((ocriscv_terminal_t *)(intptr_t)handle);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeTerminalFeed(
        JNIEnv *env, jclass cls, jlong handle, jbyteArray jdata, jint off, jint len) {
    (void)cls;
    ocriscv_terminal_t *t = (ocriscv_terminal_t *)(intptr_t)handle;
    if (!t || !jdata || off < 0 || len < 0) return;
    jsize alen = (*env)->GetArrayLength(env, jdata);
    if ((jlong)off + len > alen) return;
    jbyte *data = (*env)->GetByteArrayElements(env, jdata, NULL);
    if (!data) return;
    ocriscv_terminal_feed(t, (const uint8_t *)data + off, (size_t)len);
    (*env)->ReleaseByteArrayElements(env, jdata, data, JNI_ABORT);
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeTerminalCell(
        JNIEnv *env, jclass cls, jlong handle, jint x, jint y, jlongArray jout) {
    (void)cls;
    ocriscv_terminal_t *t = (ocriscv_terminal_t *)(intptr_t)handle;
    if (!t || !jout) return JNI_FALSE;
    ocriscv_term_cell_t cell;
    if (!ocriscv_terminal_cell(t, x, y, &cell)) return JNI_FALSE;
    jlong vals[4] = { (jlong)cell.codepoint, (jlong)cell.fg, (jlong)cell.bg, (jlong)cell.attrs };
    (*env)->SetLongArrayRegion(env, jout, 0, 4, vals);
    return JNI_TRUE;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeTerminalState(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls;
    ocriscv_terminal_t *t = (ocriscv_terminal_t *)(intptr_t)handle;
    if (!t) return NULL;
    jlong vals[8] = { ocriscv_terminal_width(t), ocriscv_terminal_height(t), ocriscv_terminal_cursor_x(t),
                      ocriscv_terminal_cursor_y(t), ocriscv_terminal_cursor_visible(t) ? 1 : 0,
                      ocriscv_terminal_is_alt_screen(t) ? 1 : 0,
                      ocriscv_terminal_application_cursor_keys(t) ? 1 : 0,
                      ocriscv_terminal_bracketed_paste(t) ? 1 : 0 };
    jlongArray out = (*env)->NewLongArray(env, 8);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, 8, vals);
    return out;
}
JNIEXPORT jstring JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeTerminalTitle(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls;
    ocriscv_terminal_t *t = (ocriscv_terminal_t *)(intptr_t)handle;
    return (*env)->NewStringUTF(env, t ? ocriscv_terminal_title(t) : "");
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeTerminalEncodeKey(
        JNIEnv *env, jclass cls, jlong handle, jint codepoint, jint special, jint mods) {
    (void)cls;
    uint8_t buf[16];
    int n = ocriscv_terminal_encode_key((const ocriscv_terminal_t *)(intptr_t)handle, (uint32_t)codepoint, special, mods, buf, sizeof(buf));
    if (n <= 0) return NULL;
    jbyteArray arr = (*env)->NewByteArray(env, n);
    if (arr) (*env)->SetByteArrayRegion(env, arr, 0, n, (const jbyte *)buf);
    return arr;
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeTerminalEncodeMouse(
        JNIEnv *env, jclass cls, jlong handle, jint button, jint x, jint y, jboolean press, jboolean release, jint mods) {
    (void)cls;
    uint8_t buf[32];
    int n = ocriscv_terminal_encode_mouse((const ocriscv_terminal_t *)(intptr_t)handle, button, x, y,
                                          press != 0, release != 0, mods, buf, sizeof(buf));
    if (n <= 0) return NULL;
    jbyteArray arr = (*env)->NewByteArray(env, n);
    if (arr) (*env)->SetByteArrayRegion(env, arr, 0, n, (const jbyte *)buf);
    return arr;
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeScreenStreamEncode(
        JNIEnv *env, jclass cls, jintArray jcur, jintArray jref, jint width, jint height,
        jboolean keyframe, jboolean allow_lossy, jlongArray jinfo) {
    (void)cls;
    if (!jcur) return NULL;
    jint *cur = (*env)->GetIntArrayElements(env, jcur, NULL);
    jint *ref = jref ? (*env)->GetIntArrayElements(env, jref, NULL) : NULL;
    if (!cur) { if (ref) (*env)->ReleaseIntArrayElements(env, jref, ref, JNI_ABORT); return NULL; }
    size_t olen = 0;
    ocriscv_screen_stream_info_t info;
    uint8_t *out = ocriscv_screen_stream_encode((const uint32_t *)cur, (const uint32_t *)ref, width, height,
                                                keyframe != 0, allow_lossy != 0, &olen, &info);
    (*env)->ReleaseIntArrayElements(env, jcur, cur, JNI_ABORT);
    if (ref) (*env)->ReleaseIntArrayElements(env, jref, ref, JNI_ABORT);
    if (!out) return NULL;
    if (jinfo) {
        jlong iv[10] = { info.keyframe ? 1 : 0, info.lossy ? 1 : 0, info.op_count, info.raw_tiles,
                         info.solid_tiles, info.xor_tiles, info.rgb565_tiles, info.copy_rects,
                         info.pal4_tiles, info.pal8_tiles };
        (*env)->SetLongArrayRegion(env, jinfo, 0, 10, iv);
    }
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)olen);
    if (arr && olen) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)olen, (const jbyte *)out);
    free(out);
    return arr;
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeScreenStreamValidate(
        JNIEnv *env, jclass cls, jbyteArray jpayload, jint width, jint height) {
    (void)cls;
    if (!jpayload) return JNI_FALSE;
    jsize len = (*env)->GetArrayLength(env, jpayload);
    jbyte *buf = (*env)->GetByteArrayElements(env, jpayload, NULL);
    if (!buf) return JNI_FALSE;
    bool ok = ocriscv_screen_stream_validate((const uint8_t *)buf, (size_t)len, width, height);
    (*env)->ReleaseByteArrayElements(env, jpayload, buf, JNI_ABORT);
    return ok ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeScreenStreamDecode(
        JNIEnv *env, jclass cls, jbyteArray jpayload, jint width, jint height, jintArray jout) {
    (void)cls;
    if (!jpayload || !jout) return NULL;
    jsize len = (*env)->GetArrayLength(env, jpayload);
    jsize olen = (*env)->GetArrayLength(env, jout);
    if ((jlong)width * height > olen) return NULL;
    jbyte *buf = (*env)->GetByteArrayElements(env, jpayload, NULL);
    jint *out = (*env)->GetIntArrayElements(env, jout, NULL);
    if (!buf || !out) {
        if (buf) (*env)->ReleaseByteArrayElements(env, jpayload, buf, JNI_ABORT);
        if (out) (*env)->ReleaseIntArrayElements(env, jout, out, JNI_ABORT);
        return NULL;
    }
    ocriscv_screen_stream_info_t info;
    bool ok = ocriscv_screen_stream_decode((const uint8_t *)buf, (size_t)len, width, height,
                                           (uint32_t *)out, &info);
    (*env)->ReleaseByteArrayElements(env, jpayload, buf, JNI_ABORT);
    (*env)->ReleaseIntArrayElements(env, jout, out, ok ? 0 : JNI_ABORT);
    if (!ok) return NULL;
    jlong iv[10] = { info.op_count, info.dirty_min_y, info.dirty_max_y, info.keyframe ? 1 : 0,
                     info.lossy ? 1 : 0, info.raw_tiles, info.solid_tiles, info.xor_tiles,
                     info.rgb565_tiles, info.copy_rects };
    jlongArray res = (*env)->NewLongArray(env, 10);
    if (res) (*env)->SetLongArrayRegion(env, res, 0, 10, iv);
    return res;
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeNetStackCreate(
        JNIEnv *env, jclass cls, jboolean attach_host) {
    (void)env; (void)cls;
    ocriscv_net_stack_t *s = ocriscv_net_stack_create(NULL, NULL);
    if (s && attach_host) (void)ocriscv_net_stack_attach_host_network(s);
    return (jlong)(intptr_t)s;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeNetStackDestroy(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_net_stack_destroy((ocriscv_net_stack_t *)(intptr_t)handle);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeNetStackConfig(
        JNIEnv *env, jclass cls, jlong handle, jint guest_ip, jint gateway_ip, jint mask, jint dns_ip) {
    (void)env; (void)cls;
    ocriscv_net_stack_config((ocriscv_net_stack_t *)(intptr_t)handle, (uint32_t)guest_ip, (uint32_t)gateway_ip,
                             (uint32_t)mask, (uint32_t)dns_ip);
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeNetStackFeedFrame(
        JNIEnv *env, jclass cls, jlong handle, jbyteArray jframe, jint len) {
    (void)cls;
    ocriscv_net_stack_t *s = (ocriscv_net_stack_t *)(intptr_t)handle;
    if (!s || !jframe || len < 0) return 0;
    jsize alen = (*env)->GetArrayLength(env, jframe);
    if (len > alen) len = alen;
    jbyte *buf = (*env)->GetByteArrayElements(env, jframe, NULL);
    if (!buf) return 0;
    size_t n = ocriscv_net_stack_handle_frame(s, (const uint8_t *)buf, (size_t)len);
    (*env)->ReleaseByteArrayElements(env, jframe, buf, JNI_ABORT);
    return (jint)n;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeNetStackPoll(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_net_stack_t *s = (ocriscv_net_stack_t *)(intptr_t)handle;
    ocriscv_net_backend_t *be = ocriscv_net_stack_backend(s);
    if (be && be->poll) be->poll(be->user);
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeNetStackPopFrame(
        JNIEnv *env, jclass cls, jlong handle, jint max_len) {
    (void)cls;
    ocriscv_net_stack_t *s = (ocriscv_net_stack_t *)(intptr_t)handle;
    if (!s || max_len <= 0) return NULL;
    uint8_t *tmp = (uint8_t *)malloc((size_t)max_len);
    if (!tmp) return NULL;
    size_t n = ocriscv_net_stack_pop_frame(s, tmp, (size_t)max_len);
    if (!n) { free(tmp); return NULL; }
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)n);
    if (arr) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)n, (const jbyte *)tmp);
    free(tmp);
    return arr;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeNetStackStats(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls;
    ocriscv_net_stack_t *s = (ocriscv_net_stack_t *)(intptr_t)handle;
    if (!s) return NULL;
    ocriscv_net_stack_stats_t st;
    ocriscv_net_stack_get_stats(s, &st);
    jlong vals[13] = { (jlong)st.frames_in, (jlong)st.frames_out, (jlong)st.arp_rx, (jlong)st.arp_tx,
                       (jlong)st.icmp_rx, (jlong)st.icmp_tx, (jlong)st.dhcp_rx, (jlong)st.dhcp_tx,
                       (jlong)st.dns_rx, (jlong)st.dns_tx, (jlong)st.udp_rx, (jlong)st.tcp_rx, (jlong)st.dropped };
    jlongArray out = (*env)->NewLongArray(env, 13);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, 13, vals);
    return out;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeGptRepairBytes(
        JNIEnv *env, jclass cls, jbyteArray jdisk, jlong source_virtual_size) {
    (void)cls;
    if (!jdisk) return NULL;
    jsize len = (*env)->GetArrayLength(env, jdisk);
    jbyte *buf = (*env)->GetByteArrayElements(env, jdisk, NULL);
    if (!buf) return NULL;
    ocriscv_block_backend_t *be = ocriscv_block_backend_memory_create(buf, (size_t)len, false, false);
    if (!be) { (*env)->ReleaseByteArrayElements(env, jdisk, buf, JNI_ABORT); return NULL; }
    ocriscv_gpt_repair_result_t rr;
    bool ok = ocriscv_gpt_repair_after_download(be, (uint64_t)source_virtual_size, &rr);
    ocriscv_block_backend_destroy(be);
    (*env)->ReleaseByteArrayElements(env, jdisk, buf, ok ? 0 : JNI_ABORT);
    if (!ok) return NULL;
    jlong vals[10] = { rr.repaired ? 1 : 0, rr.recovered_primary_from_backup ? 1 : 0,
                       rr.updated_tables ? 1 : 0, rr.updated_protective_mbr ? 1 : 0,
                       rr.synthesized_protective_mbr ? 1 : 0,
                       (jlong)rr.old_alternate_lba, (jlong)rr.new_alternate_lba,
                       (jlong)rr.new_last_usable_lba, rr.partition_entries, 0 };
    jlongArray out = (*env)->NewLongArray(env, 10);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, 10, vals);
    return out;
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcCreate(
        JNIEnv *env, jclass cls) {
    (void)env; (void)cls;
    return (jlong)(intptr_t)ocriscv_rtc_create(NULL, 0, NULL, NULL);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcDestroy(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_rtc_destroy((ocriscv_rtc_t *)(intptr_t)handle);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcSetNow(
        JNIEnv *env, jclass cls, jlong handle, jlong now_ns) {
    (void)env; (void)cls;
    ocriscv_rtc_set_external_time((ocriscv_rtc_t *)(intptr_t)handle, (uint64_t)now_ns);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcRead(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width) {
    (void)env; (void)cls;
    ocriscv_device_t *d = ocriscv_rtc_device((ocriscv_rtc_t *)(intptr_t)handle);
    return (d && d->ops && d->ops->read) ? (jlong)d->ops->read(d->ctx, (uint64_t)offset, (uint32_t)width) : 0;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcWrite(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width, jlong value) {
    (void)env; (void)cls;
    ocriscv_device_t *d = ocriscv_rtc_device((ocriscv_rtc_t *)(intptr_t)handle);
    if (d && d->ops && d->ops->write) d->ops->write(d->ctx, (uint64_t)offset, (uint32_t)width, (uint64_t)value);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcReset(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_device_t *d = ocriscv_rtc_device((ocriscv_rtc_t *)(intptr_t)handle);
    if (d && d->ops && d->ops->reset) d->ops->reset(d->ctx);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcTick(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_rtc_tick((ocriscv_rtc_t *)(intptr_t)handle);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcTimeOffset(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jlong)ocriscv_rtc_time_offset_ns((const ocriscv_rtc_t *)(intptr_t)handle);
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcAlarmRunning(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return ocriscv_rtc_is_alarm_running((const ocriscv_rtc_t *)(intptr_t)handle) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcIrqEnabled(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return ocriscv_rtc_is_irq_enabled((const ocriscv_rtc_t *)(intptr_t)handle) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcIrqPending(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return ocriscv_rtc_is_irq_pending((const ocriscv_rtc_t *)(intptr_t)handle) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcGetState(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls;
    ocriscv_rtc_t *r = (ocriscv_rtc_t *)(intptr_t)handle;
    if (!r) return NULL;
    ocriscv_rtc_state_t st;
    ocriscv_rtc_get_state(r, &st);
    jlong v[6] = { (jlong)st.time_offset_ns, (jlong)st.latched_high, (jlong)st.alarm_next_ns,
                   st.alarm_running ? 1 : 0, st.irq_enabled ? 1 : 0, st.irq_pending ? 1 : 0 };
    jlongArray out = (*env)->NewLongArray(env, 6);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, 6, v);
    return out;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcSetState(
        JNIEnv *env, jclass cls, jlong handle, jlongArray jstate) {
    (void)cls;
    ocriscv_rtc_t *r = (ocriscv_rtc_t *)(intptr_t)handle;
    if (!r || !jstate || (*env)->GetArrayLength(env, jstate) < 6) return;
    jlong v[6]; (*env)->GetLongArrayRegion(env, jstate, 0, 6, v);
    ocriscv_rtc_state_t st;
    st.time_offset_ns = (uint64_t)v[0]; st.latched_high = (uint32_t)v[1]; st.alarm_next_ns = (uint64_t)v[2];
    st.alarm_running = v[3] != 0; st.irq_enabled = v[4] != 0; st.irq_pending = v[5] != 0;
    ocriscv_rtc_set_state(r, &st);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgCreate(
        JNIEnv *env, jclass cls, jlong machine_handle, jint wait_ms, jboolean nographic, jint num_harts) {
    (void)env; (void)cls;
    ocriscv_machine_t *machine = (ocriscv_machine_t *)(uintptr_t)machine_handle;
    if (!machine) return 0;
    return (jlong)(intptr_t)ocriscv_fwcfg_create(machine, wait_ms, nographic != 0, (uint32_t)num_harts);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgDestroy(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_fwcfg_destroy((ocriscv_fwcfg_t *)(intptr_t)handle);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgRead(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width) {
    (void)env; (void)cls;
    ocriscv_device_t *d = ocriscv_fwcfg_device((ocriscv_fwcfg_t *)(intptr_t)handle);
    return (d && d->ops && d->ops->read) ? (jlong)d->ops->read(d->ctx, (uint64_t)offset, (uint32_t)width) : 0;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgWrite(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width, jlong value) {
    (void)env; (void)cls;
    ocriscv_device_t *d = ocriscv_fwcfg_device((ocriscv_fwcfg_t *)(intptr_t)handle);
    if (d && d->ops && d->ops->write) d->ops->write(d->ctx, (uint64_t)offset, (uint32_t)width, (uint64_t)value);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgReset(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_device_t *d = ocriscv_fwcfg_device((ocriscv_fwcfg_t *)(intptr_t)handle);
    if (d && d->ops && d->ops->reset) d->ops->reset(d->ctx);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgSetBootMenuWait(
        JNIEnv *env, jclass cls, jlong handle, jint wait_ms) {
    (void)env; (void)cls; ocriscv_fwcfg_set_boot_menu_wait((ocriscv_fwcfg_t *)(intptr_t)handle, wait_ms);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgSetNographic(
        JNIEnv *env, jclass cls, jlong handle, jboolean nographic) {
    (void)env; (void)cls; ocriscv_fwcfg_set_nographic((ocriscv_fwcfg_t *)(intptr_t)handle, nographic != 0);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgSetNumHarts(
        JNIEnv *env, jclass cls, jlong handle, jint num_harts) {
    (void)env; (void)cls; ocriscv_fwcfg_set_num_harts((ocriscv_fwcfg_t *)(intptr_t)handle, (uint32_t)num_harts);
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgPutFile(
        JNIEnv *env, jclass cls, jlong handle, jstring jname, jbyteArray jdata) {
    (void)cls;
    ocriscv_fwcfg_t *f = (ocriscv_fwcfg_t *)(intptr_t)handle;
    if (!f || !jname) return JNI_FALSE;
    char *name = npb_utf(env, jname); if (!name) return JNI_FALSE;
    jsize len = jdata ? (*env)->GetArrayLength(env, jdata) : 0;
    jbyte *data = jdata ? (*env)->GetByteArrayElements(env, jdata, NULL) : NULL;
    int rc = ocriscv_fwcfg_put_file(f, name, data, (size_t)len);
    if (data) (*env)->ReleaseByteArrayElements(env, jdata, data, JNI_ABORT);
    free(name);
    return rc == 0 ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgRemoveFile(
        JNIEnv *env, jclass cls, jlong handle, jstring jname) {
    (void)cls;
    ocriscv_fwcfg_t *f = (ocriscv_fwcfg_t *)(intptr_t)handle;
    char *name = npb_utf(env, jname);
    if (f && name) ocriscv_fwcfg_remove_file(f, name);
    free(name);
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgSelector(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls; return ocriscv_fwcfg_selector((const ocriscv_fwcfg_t *)(intptr_t)handle);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgSetSelector(
        JNIEnv *env, jclass cls, jlong handle, jint selector) {
    (void)env; (void)cls; ocriscv_fwcfg_set_selector((ocriscv_fwcfg_t *)(intptr_t)handle, (uint16_t)selector);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgDataOffset(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls; return (jlong)ocriscv_fwcfg_data_offset((const ocriscv_fwcfg_t *)(intptr_t)handle);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgSetDataOffset(
        JNIEnv *env, jclass cls, jlong handle, jlong offset) {
    (void)env; (void)cls; ocriscv_fwcfg_set_data_offset((ocriscv_fwcfg_t *)(intptr_t)handle, (uint64_t)offset);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgDmaHigh(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls; return (jlong)ocriscv_fwcfg_dma_addr_high((const ocriscv_fwcfg_t *)(intptr_t)handle);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgSetDmaHigh(
        JNIEnv *env, jclass cls, jlong handle, jlong high) {
    (void)env; (void)cls; ocriscv_fwcfg_set_dma_addr_high((ocriscv_fwcfg_t *)(intptr_t)handle, (uint64_t)high);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartCreate(
        JNIEnv *env, jclass cls, jlong base_addr) {
    (void)env; (void)cls;
    return (jlong)(intptr_t)ocriscv_uart_create(NULL, OCRISCV_UART_IRQ, (uint64_t)base_addr);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartDestroy(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_uart_destroy((ocriscv_uart_t *)(intptr_t)handle);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartRead(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width) {
    (void)env; (void)cls;
    ocriscv_device_t *d = ocriscv_uart_device((ocriscv_uart_t *)(intptr_t)handle);
    return (d && d->ops && d->ops->read) ? (jlong)d->ops->read(d->ctx, (uint64_t)offset, (uint32_t)width) : 0;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartWrite(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width, jlong value) {
    (void)env; (void)cls;
    ocriscv_device_t *d = ocriscv_uart_device((ocriscv_uart_t *)(intptr_t)handle);
    if (d && d->ops && d->ops->write) d->ops->write(d->ctx, (uint64_t)offset, (uint32_t)width, (uint64_t)value);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartReset(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_device_t *d = ocriscv_uart_device((ocriscv_uart_t *)(intptr_t)handle);
    if (d && d->ops && d->ops->reset) d->ops->reset(d->ctx);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartPushRxByte(
        JNIEnv *env, jclass cls, jlong handle, jint value) {
    (void)env; (void)cls; ocriscv_uart_push_rx((ocriscv_uart_t *)(intptr_t)handle, (uint32_t)value & 0xFFU);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartPushRxBytes(
        JNIEnv *env, jclass cls, jlong handle, jbyteArray jdata, jint off, jint len) {
    (void)cls; ocriscv_uart_t *u = (ocriscv_uart_t *)(intptr_t)handle;
    if (!u || !jdata || off < 0 || len <= 0) return;
    jsize alen = (*env)->GetArrayLength(env, jdata); if ((jlong)off + len > alen) return;
    jbyte *data = (*env)->GetByteArrayElements(env, jdata, NULL); if (!data) return;
    ocriscv_uart_push_rx_bytes(u, data + off, (size_t)len);
    (*env)->ReleaseByteArrayElements(env, jdata, data, JNI_ABORT);
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartPollRx(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls; return (jint)ocriscv_uart_poll_rx((ocriscv_uart_t *)(intptr_t)handle);
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartDrainTx(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls; ocriscv_uart_t *u = (ocriscv_uart_t *)(intptr_t)handle;
    size_t n = ocriscv_uart_tx_count(u);
    uint8_t *tmp = (uint8_t *)malloc(n ? n : 1U); if (!tmp) return NULL;
    size_t got = n ? ocriscv_uart_drain_tx(u, tmp, n) : 0;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)got);
    if (arr && got) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)got, (const jbyte *)tmp);
    free(tmp); return arr;
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartHostWrite(
        JNIEnv *env, jclass cls, jlong handle, jbyteArray jdata, jint off, jint len) {
    (void)cls; ocriscv_uart_t *u = (ocriscv_uart_t *)(intptr_t)handle;
    if (!u || !jdata || off < 0 || len <= 0) return JNI_FALSE;
    jsize alen = (*env)->GetArrayLength(env, jdata); if ((jlong)off + len > alen) return JNI_FALSE;
    jbyte *data = (*env)->GetByteArrayElements(env, jdata, NULL); if (!data) return JNI_FALSE;
    bool q = ocriscv_uart_host_write(u, data + off, (size_t)len);
    (*env)->ReleaseByteArrayElements(env, jdata, data, JNI_ABORT);
    return q ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartTakeQuery(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls; return ocriscv_uart_take_query_event((ocriscv_uart_t *)(intptr_t)handle) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartStateVersion(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls; return (jlong)ocriscv_uart_state_version((const ocriscv_uart_t *)(intptr_t)handle);
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartTxCount(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls; return (jint)ocriscv_uart_tx_count((const ocriscv_uart_t *)(intptr_t)handle);
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartRxCount(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls; return (jint)ocriscv_uart_rx_count((const ocriscv_uart_t *)(intptr_t)handle);
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartAvailableRxSpace(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls; return (jint)ocriscv_uart_available_rx_space((const ocriscv_uart_t *)(intptr_t)handle);
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartFastTxSafe(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return ocriscv_uart_is_fast_tx_safe((const ocriscv_uart_t *)(intptr_t)handle) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartIrqAsserted(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return ocriscv_uart_irq_asserted((const ocriscv_uart_t *)(intptr_t)handle) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartRxIrqEnabled(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return ocriscv_uart_is_rx_irq_enabled((const ocriscv_uart_t *)(intptr_t)handle) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jintArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartStateRegs(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls;
    ocriscv_uart_state_t st;
    if (!ocriscv_uart_export_state((const ocriscv_uart_t *)(intptr_t)handle, &st)) return NULL;
    jint vals[8] = { st.ier, st.lcr, st.mcr, st.scr, st.dll, st.dlm, st.fifo_enabled ? 1 : 0, st.tx_irq_pending ? 1 : 0 };
    ocriscv_uart_state_free(&st);
    jintArray out = (*env)->NewIntArray(env, 8);
    if (out) (*env)->SetIntArrayRegion(env, out, 0, 8, vals);
    return out;
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartCopyRx(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls; ocriscv_uart_state_t st;
    if (!ocriscv_uart_export_state((const ocriscv_uart_t *)(intptr_t)handle, &st)) return NULL;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)st.rx_len);
    if (arr && st.rx_len) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)st.rx_len, (const jbyte *)st.rx_data);
    ocriscv_uart_state_free(&st); return arr;
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartCopyTx(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls; ocriscv_uart_state_t st;
    if (!ocriscv_uart_export_state((const ocriscv_uart_t *)(intptr_t)handle, &st)) return NULL;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)st.tx_len);
    if (arr && st.tx_len) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)st.tx_len, (const jbyte *)st.tx_data);
    ocriscv_uart_state_free(&st); return arr;
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartImportState(
        JNIEnv *env, jclass cls, jlong handle, jintArray jregs, jbyteArray jrx, jbyteArray jtx) {
    (void)cls; ocriscv_uart_t *u = (ocriscv_uart_t *)(intptr_t)handle;
    if (!u) return JNI_FALSE;
    ocriscv_uart_state_t st; memset(&st, 0, sizeof(st));
    if (jregs && (*env)->GetArrayLength(env, jregs) >= 8) {
        jint vals[8]; (*env)->GetIntArrayRegion(env, jregs, 0, 8, vals);
        st.ier = vals[0]; st.lcr = vals[1]; st.mcr = vals[2]; st.scr = vals[3]; st.dll = vals[4]; st.dlm = vals[5];
        st.fifo_enabled = vals[6] != 0; st.tx_irq_pending = vals[7] != 0;
    }
    jbyte *rptr = jrx ? (*env)->GetByteArrayElements(env, jrx, NULL) : NULL;
    jbyte *tptr = jtx ? (*env)->GetByteArrayElements(env, jtx, NULL) : NULL;
    if (jrx) { st.rx_data = (uint8_t *)rptr; st.rx_len = (size_t)(*env)->GetArrayLength(env, jrx); }
    if (jtx) { st.tx_data = (uint8_t *)tptr; st.tx_len = (size_t)(*env)->GetArrayLength(env, jtx); }
    bool ok = ocriscv_uart_import_state(u, &st);
    if (rptr) (*env)->ReleaseByteArrayElements(env, jrx, rptr, JNI_ABORT);
    if (tptr) (*env)->ReleaseByteArrayElements(env, jtx, tptr, JNI_ABORT);
    return ok ? JNI_TRUE : JNI_FALSE;
}

#endif /* OCRISCV_JNI_PLATFORM_H */
