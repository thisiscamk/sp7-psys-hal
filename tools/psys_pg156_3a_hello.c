#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <x86intrin.h>

#ifndef __user
#define __user
#endif
#include "uapi/linux/ipu-psys.h"
#include "ia_cmc_parser.h"
#include "ia_aiq.h"
#include "ia_isp_bxt.h"
#include "ia_isp_bxt_statistics_types.h"
#include "ia_pal_types_isp_ids_autogen.h"
#include "ipu_process_group_wrapper.h"
#include "ia_css_psys_process_group.h"
#include "ia_css_psys_process_group.hsys.user.h"
#include "ia_css_psys_terminal.h"
#include "ia_css_psys_program_group_manifest.h"
#include "ia_css_program_group_data.h"
#include "ia_css_program_group_data_defs.h"

extern ipu_pg_die_t _ipu_pg_die_init_with_kernel_bitmap(
    const ia_binary_data *ipu_parameters, uint32_t pg_spec, uint8_t fc,
    const ipu_pg_die_fragment_desc_t *fd, uint64_t kbitmap, const void *rbm);

static void flush_buf(const void *p, size_t n) {
    const char *c = (const char *)((uintptr_t)p & ~63UL);
    const char *e = (const char *)p + n;
    for (; c < e; c += 64) _mm_clflush(c);
    _mm_mfence();
}
#define ALIGN_UP(x, a) (((x) + ((a) - 1)) & ~((a) - 1))
struct psys_buf { void *ptr; size_t size; int fd; struct ipu_psys_buffer ioc; };
static int alloc_aligned_buf(struct psys_buf *b, size_t size, uint32_t flags) {
    memset(b, 0, sizeof(*b));
    b->size = ALIGN_UP(size < 4096 ? 4096 : size, 4096);
    if (posix_memalign(&b->ptr, 4096, b->size) != 0) return -1;
    memset(b->ptr, 0, b->size);
    b->fd = -1; b->ioc.len = b->size; b->ioc.base.userptr = b->ptr;
    b->ioc.flags = flags | IPU_BUFFER_FLAG_USERPTR; b->ioc.bytes_used = (uint32_t)size;
    return 0;
}
static int reg_buf(int fd, struct psys_buf *b) {
    if (ioctl(fd, IPU_IOC_GETBUF, &b->ioc) < 0) return -1;
    b->fd = b->ioc.base.fd;
    if (ioctl(fd, IPU_IOC_MAPBUF, (unsigned long)b->fd) < 0) return -1;
    return 0;
}
static void unreg_buf(int fd, struct psys_buf *b) {
    if (b->fd >= 0) {
        ioctl(fd, IPU_IOC_UNMAPBUF, (unsigned long)b->fd);
        ioctl(fd, IPU_IOC_PUTBUF, &b->ioc);
        close(b->fd);
        b->fd = -1;
    }
    free(b->ptr); b->ptr = NULL;
}
static uint8_t *load_file(const char *p, size_t *sz) {
    FILE *f = fopen(p, "rb"); fseek(f, 0, SEEK_END); *sz = ftell(f); fseek(f, 0, SEEK_SET);
    uint8_t *b = malloc(*sz); fread(b, 1, *sz, f); fclose(f); return b;
}
static void *load_pg_manifest(int psys_fd, uint32_t want_id, uint32_t *out_sz) {
    for (uint32_t idx = 0; idx < 32; idx++) {
        struct ipu_psys_manifest m = { .index = idx };
        if (ioctl(psys_fd, IPU_IOC_GET_MANIFEST, &m) < 0) { if (errno == EINVAL) break; continue; }
        if (!m.size) continue;
        void *mb = malloc(m.size); m.manifest = mb;
        if (ioctl(psys_fd, IPU_IOC_GET_MANIFEST, &m) == 0 &&
            ia_css_program_group_manifest_get_program_group_ID(mb) == want_id) {
            *out_sz = m.size; return mb;
        }
        free(mb);
    }
    return NULL;
}

int main(void) {
    uint16_t w = 1280, h = 960;
    int psys_fd = open("/dev/ipu-psys0", O_RDWR);
    uint32_t msz = 0;
    void *mbuf = load_pg_manifest(psys_fd, 156, &msz);
    uint64_t use_bm = 0x1d1f43fbfffdffdeULL;

    size_t csz = 0;
    uint8_t *cpf = load_file("win-drv/extracted/OV5693_13P2BA540_ICL.cpf", &csz);
    ia_binary_data aiqb = {0};
    for (size_t o = 0; o + 24 <= csz; o += 4)
        if (!memcmp(cpf + o, "AIQB", 4)) { aiqb.data = cpf + o; aiqb.size = *(uint32_t *)(cpf + o + 4); break; }

    size_t rsz = 0;
    uint8_t *raw_full = load_file("captures/ov5693_2592x1944_sbggr10.raw", &rsz);

    ia_cmc_t *cmc = ia_cmc_parser_init(&aiqb);
    ia_aiq *aiq = ia_aiq_init(&aiqb, NULL, NULL, 80, 60, 1, cmc, NULL);
    ia_isp_bxt *isp = ia_isp_bxt_init(&aiqb, NULL, 80, 60, 1, NULL);

    ia_aiq_exposure_sensor_descriptor sdesc = { 160.0f, 2688, 1984, 40, 0, 0, 4, 4 };
    ia_aiq_frame_params fparams = { .cropped_image_width = w, .cropped_image_height = h,
        .horizontal_scaling_numerator = 1, .horizontal_scaling_denominator = 1,
        .vertical_scaling_numerator = 1, .vertical_scaling_denominator = 1 };
    ia_isp_bxt_resolution_info_t res = { w, h, 0, 0, 0, 0, w, h, 0, 0, 0, 0 };
    ia_isp_bxt_run_kernels_t ks[] = {
        { 0, ia_pal_uuid_isp_bxt_isl_inputcrop,        kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_norm_lin,             kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_blc,                  kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_gridbaseob,           kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_linearization,        kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_lsc,                  kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_dpc,                  kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_dpc_1_1,                  kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_disparity,            kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_applycorrection,      kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_vcsc_video,           kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_inputscalerv2,        kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_awbstatistics,        kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_af_awb_fr_statistics, kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_3a_ccm,               kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_aestatistics,         kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_pxl_crop_bayer_a,         kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_pxl_crop_yuv_a,           kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_wb,                   kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_rynr_splitter,        kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_rynr_collector,       kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_bnlm,                 kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_vcud,                 kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_demosaic,             kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_ccm,                  kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_acm,                  kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_vcr2,                 kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_csc,                  kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_gammatm,              kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_sc_iefd_v2,               kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_dvsstatistics,        kernel_disable, &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_xnr4_m,               kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_xnr4_mh,              kernel_enable,  &res, &res, {0}, {10, 10} },
        { 0, ia_pal_uuid_isp_bxt_cropvideo,            kernel_enable,  &res, &res, {0}, {10, 10} },
    };
    ia_isp_bxt_program_group pg_spec = { sizeof(ks)/sizeof(ks[0]), ks, 0 };

    for (int iter = 0; iter < 3; iter++) {
        ia_aiq_ae_input_params ae_in = { .num_exposures = 1, .frame_use = ia_aiq_frame_use_preview,
            .flash_mode = ia_aiq_flash_mode_off, .operation_mode = ia_aiq_ae_operation_mode_automatic,
            .metering_mode = ia_aiq_ae_metering_mode_evaluative, .priority_mode = ia_aiq_ae_priority_mode_normal,
            .flicker_reduction_mode = ia_aiq_ae_flicker_reduction_off, .sensor_descriptor = &sdesc };
        ia_aiq_ae_results *ae_res = NULL; ia_aiq_ae_run(aiq, &ae_in, &ae_res);
        ia_aiq_awb_input_params awb_in = { .frame_use = ia_aiq_frame_use_preview, .scene_mode = ia_aiq_awb_operation_mode_auto };
        ia_aiq_awb_results *awb_res = NULL; ia_aiq_awb_run(aiq, &awb_in, &awb_res);
        ia_aiq_gbce_input_params gbce_in = { .gbce_level = ia_aiq_gbce_level_use_tuning, .tone_map_level = ia_aiq_tone_map_level_default, .frame_use = ia_aiq_frame_use_preview, .ev_shift = 0.0f };
        ia_aiq_gbce_results *gbce_res = NULL; ia_aiq_gbce_run(aiq, &gbce_in, &gbce_res);
        ia_aiq_pa_input_params pa_in = { .awb_results = awb_res, .exposure_params = ae_res->exposures[0].exposure };
        ia_aiq_pa_results *pa_res = NULL; ia_aiq_pa_run(aiq, &pa_in, &pa_res);
        ia_aiq_sa_input_params sa_in = { .sensor_frame_params = &fparams, .awb_results = awb_res, .frame_use = ia_aiq_frame_use_preview };
        ia_aiq_sa_results *sa_res = NULL; ia_aiq_sa_run(aiq, &sa_in, &sa_res);

        printf("\n=== ITER %d: AE(t=%dus again=%.2f) AWB(rg=%.3f bg=%.3f cct=%u) PA(r=%.2f g=%.2f b=%.2f) ===\n",
               iter, ae_res->exposures[0].exposure->exposure_time_us, ae_res->exposures[0].exposure->analog_gain,
               awb_res->final_r_per_g, awb_res->final_b_per_g, awb_res->cct_estimate,
               pa_res->color_gains.r, pa_res->color_gains.gr, pa_res->color_gains.b);

        ia_isp_bxt_input_params isp_in = {
            .sensor_frame_params = &fparams, .awb_results = awb_res, .gbce_results = gbce_res,
            .ae_results = ae_res, .pa_results = pa_res, .sa_results = sa_res,
            .program_group = &pg_spec, .media_format = media_format_bt709_8b
        };
        ia_binary_data pal = {0};
        ia_isp_bxt_run(isp, &isp_in, &pal);

        ipu_pg_die_fragment_desc_t fd = { w, h, 0, 0 };
        ipu_pg_die_t die = _ipu_pg_die_init_with_kernel_bitmap(&pal, (156u << 16), 1, &fd, use_bm, NULL);
        uint32_t pgsz = ipu_pg_die_sizeof_process_group(die);
        struct psys_buf pg_buf; alloc_aligned_buf(&pg_buf, pgsz, IPU_BUFFER_FLAG_INPUT);
        ia_binary_data pg_bin = { pg_buf.ptr, pgsz };
        ipu_pg_die_create_process_group(die, &pg_bin);
        ia_css_process_group_t *pg = pg_buf.ptr;
        ia_css_process_group_set_fragment_state(pg, 0);
        ia_css_process_group_set_fragment_limit(pg, 1);
        uint8_t nt = ia_css_process_group_get_terminal_count(pg);

        struct psys_buf *tbufs = calloc(nt, sizeof(*tbufs));
        int out_idx = -1;
        uint32_t out_bytes = (uint32_t)w * h * 3;
        for (uint8_t i = 0; i < nt; i++) {
            ia_css_terminal_t *term = ia_css_process_group_get_terminal(pg, i);
            uint16_t mi = term->tm_index;
            if (term->terminal_type == IA_CSS_TERMINAL_TYPE_DATA_IN) {
                uint32_t rb = ((w + 50) / 51) * 64;
                alloc_aligned_buf(&tbufs[i], rb * h, IPU_BUFFER_FLAG_INPUT);
                const uint16_t *src = (const uint16_t *)raw_full;
                for (uint32_t y = 0; y < h; y++) {
                    uint8_t *o = (uint8_t *)tbufs[i].ptr + y * rb;
                    for (uint32_t b = 0; b < w; b += 51) {
                        uint8_t blk[64] = {0};
                        for (uint32_t k = 0; k < 51 && b + k < w; k++) {
                            int sv = 64 + ((int)src[(493 + y) * 2592 + 656 + b + k] - 16) * 4;
                            uint32_t v = sv < 0 ? 0 : (sv > 1023 ? 1023 : (uint32_t)sv);
                            int bit = k * 10;
                            blk[bit >> 3] |= (v << (bit & 7)) & 0xff;
                            blk[(bit >> 3) + 1] |= (v >> (8 - (bit & 7))) & 0xff;
                        }
                        memcpy(o, blk, 64); o += 64;
                    }
                }
                ia_css_data_terminal_t *dt = (void *)term;
                ia_css_frame_descriptor_t *fdesc = ia_css_data_terminal_get_frame_descriptor(dt);
                fdesc->frame_format_type = IA_CSS_DATA_FORMAT_BAYER_GRBG;
                fdesc->dimension[0] = w; fdesc->dimension[1] = h;
                fdesc->stride[0] = rb; fdesc->bpp = 10; fdesc->bpe = 10; fdesc->plane_count = 1;
                ia_css_fragment_descriptor_t *frd = ia_css_data_terminal_get_fragment_descriptor(dt, 0);
                frd->dimension[0] = w; frd->dimension[1] = h;
                ia_css_frame_t *fr = ia_css_data_terminal_get_frame(dt);
                fr->buffer_state = IA_CSS_BUFFER_FULL; fr->access_type = IA_CSS_ACCESS_READ;
                fr->pointer_state = IA_CSS_POINTER_VALID; fr->access_scope = IA_CSS_ACCESS_PUBLIC;
                fr->data_bytes = rb * h;
            } else if (term->terminal_type == IA_CSS_TERMINAL_TYPE_DATA_OUT) {
                out_idx = i;
                alloc_aligned_buf(&tbufs[i], out_bytes, IPU_BUFFER_FLAG_OUTPUT);
                ia_css_data_terminal_t *dt = (void *)term;
                ia_css_frame_descriptor_t *fdesc = ia_css_data_terminal_get_frame_descriptor(dt);
                fdesc->frame_format_type = IA_CSS_DATA_FORMAT_YUV420;
                fdesc->dimension[0] = w; fdesc->dimension[1] = h;
                fdesc->stride[0] = w * 2; fdesc->bpp = 16; fdesc->bpe = 16; fdesc->plane_count = 3;
                fdesc->plane_offsets[0] = 0; fdesc->plane_offsets[1] = w * h * 2;
                fdesc->plane_offsets[2] = w * h * 2 + (w/2)*(h/2)*2;
                ia_css_fragment_descriptor_t *frd = ia_css_data_terminal_get_fragment_descriptor(dt, 0);
                frd->dimension[0] = w; frd->dimension[1] = h;
                ia_css_frame_t *fr = ia_css_data_terminal_get_frame(dt);
                fr->buffer_state = IA_CSS_BUFFER_EMPTY; fr->access_type = IA_CSS_ACCESS_WRITE;
                fr->pointer_state = IA_CSS_POINTER_VALID; fr->access_scope = IA_CSS_ACCESS_PUBLIC;
                fr->data_bytes = out_bytes;
            } else {
                uint32_t psz = 0; ipu_pg_die_get_terminal_payload_size(die, &pg_bin, mi, &psz);
                int is_out = (term->terminal_type == IA_CSS_TERMINAL_TYPE_PARAM_CACHED_OUT ||
                              term->terminal_type == IA_CSS_TERMINAL_TYPE_PARAM_SPATIAL_OUT);
                alloc_aligned_buf(&tbufs[i], psz ? psz : 4096, is_out ? IPU_BUFFER_FLAG_OUTPUT : IPU_BUFFER_FLAG_INPUT);
                ia_binary_data pay = { tbufs[i].ptr, tbufs[i].size };
                ipu_pg_die_encode_terminal_payload(die, &pg_bin, mi, &pay, 0);
            }
        }
        reg_buf(psys_fd, &pg_buf);
        struct ipu_psys_buffer *cb = calloc(nt, sizeof(*cb));
        for (uint8_t i = 0; i < nt; i++) { reg_buf(psys_fd, &tbufs[i]); cb[i] = tbufs[i].ioc; }
        flush_buf(pg_buf.ptr, pg_buf.size);
        for (uint8_t i = 0; i < nt; i++) flush_buf(tbufs[i].ptr, tbufs[i].size);

        struct ipu_psys_command cmd = {
            .issue_id = 156 + iter, .user_token = 0x3A000000ULL + iter, .priority = IPU_PSYS_CMD_PRIORITY_HIGH,
            .pg_manifest = mbuf, .buffers = cb, .pg = pg_buf.fd,
            .pg_manifest_size = msz, .bufcount = nt, .frame_counter = iter + 1,
        };
        ioctl(psys_fd, IPU_IOC_QCMD, &cmd);
        struct pollfd pfd = { .fd = psys_fd, .events = POLLIN };
        if (poll(&pfd, 1, 5000) > 0) {
            struct ipu_psys_event ev = {0};
            ioctl(psys_fd, IPU_IOC_DQEVENT, &ev);
            printf("  HW PG 156 done: err=%u state=%d cycles=(%u/%u/%u)\n", ev.error,
                   (int)ia_css_process_group_get_state(pg),
                   ia_css_process_group_get_pg_load_cycles(pg),
                   ia_css_process_group_get_pg_init_cycles(pg),
                   ia_css_process_group_get_pg_processing_cycles(pg));
            /* Decode 3A output terminals into PAL binary and feed back into ia_aiq! */
            for (uint8_t i = 0; i < nt; i++) {
                ia_css_terminal_t *term = ia_css_process_group_get_terminal(pg, i);
                if (tbufs[i].ioc.flags & IPU_BUFFER_FLAG_OUTPUT) flush_buf(tbufs[i].ptr, tbufs[i].size);
                if (term->terminal_type == IA_CSS_TERMINAL_TYPE_PARAM_CACHED_OUT ||
                    term->terminal_type == IA_CSS_TERMINAL_TYPE_PARAM_SPATIAL_OUT) {
                    ia_binary_data pay = { tbufs[i].ptr, tbufs[i].ioc.bytes_used };
                    css_err_t drc = ipu_pg_die_decode_terminal_payload_cached(die, &pg_bin, term->tm_index, &pay);
                    printf("  decode mi=%u type=%u rc=%d\n", term->tm_index, term->terminal_type, drc);
                }
            }
            ia_binary_data stats_bin = {0};
            css_err_t src2 = ipu_pg_die_serialize_decode_cache(die, &stats_bin);
            if (src2 == 0 && stats_bin.size > 0 && !stats_bin.data) {
                stats_bin.data = calloc(1, stats_bin.size);
                src2 = ipu_pg_die_serialize_decode_cache(die, &stats_bin);
            }
            printf("  serialize_decode_cache rc=%d data=%p size=%u\n", src2, stats_bin.data, stats_bin.size);
            if (src2 == 0 && stats_bin.size > 0) {
                ia_isp_bxt_statistics_query_results_t qr = {0};
                ia_err qrc = ia_isp_bxt_statistics_query(isp, &stats_bin, &qr);
                printf("  stats_query rc=%d: rgbs=%d af=%d hist=%d\n", qrc, qr.rgbs_grid, qr.af_grid, qr.histograms); fflush(stdout);
                ia_aiq_rgbs_grid *rgbs = NULL;
                ia_aiq_grid *ir_grid = NULL;
                ia_aiq_af_grid *af = NULL;
                ia_aiq_histogram *hist = NULL;
                ia_err c1 = qr.rgbs_grid ? ia_isp_bxt_statistics_convert_awb_from_binary_v2(isp, &stats_bin, NULL, ae_res, &rgbs, &ir_grid) : -1;
                ia_err c2 = qr.af_grid ? ia_isp_bxt_statistics_convert_af_from_binary(isp, &stats_bin, &af) : -1;
                ia_err c3 = qr.histograms ? ia_isp_bxt_statistics_convert_ae_from_binary(isp, &stats_bin, &hist) : -1;
                printf("  convert stats: awb=%d(%p %ux%u) af=%d(%p) ae=%d(%p)\n",
                       c1, (void*)rgbs, rgbs ? rgbs->grid_width : 0, rgbs ? rgbs->grid_height : 0,
                       c2, (void*)af, c3, (void*)hist);
                const ia_aiq_rgbs_grid *rgbs_arr[1] = { rgbs };
                const ia_aiq_af_grid *af_arr[1] = { af };
                const ia_aiq_histogram *hist_arr[1] = { hist };
                ia_aiq_statistics_input_params_v1 sin = {
                    .frame_id = iter + 1, .frame_timestamp = (uint64_t)(iter + 1) * 33333ULL,
                    .frame_ae_parameters = ae_res,
                    .rgbs_grids = rgbs ? rgbs_arr : NULL, .num_rgbs_grids = rgbs ? 1 : 0,
                    .external_histograms = NULL, .num_external_histograms = 0,
                    .frame_pa_parameters = pa_res,
                    .awb_results = awb_res,
                };
                ia_err sr = ia_aiq_statistics_set_v1(aiq, &sin);
                printf("  ia_aiq_statistics_set rc=%d\n", sr);
            }
            if (iter == 2 && out_idx >= 0) {
                FILE *of = fopen("/tmp/psys_pg156_3a_final.yuv", "wb");
                fwrite(tbufs[out_idx].ptr, 1, out_bytes, of); fclose(of);
            }
        }
        for (uint8_t i = 0; i < nt; i++) unreg_buf(psys_fd, &tbufs[i]);
        unreg_buf(psys_fd, &pg_buf);
        free(tbufs); free(cb);
        ipu_pg_die_destroy(die);
    }
    return 0;
}
