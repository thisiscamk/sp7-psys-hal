#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <linux/v4l2-subdev.h>
#include <math.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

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

#define ALIGN_UP(x, a) (((x) + ((a) - 1)) & ~((a) - 1))

static double now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000.0 + ts.tv_nsec * 1e-6;
}

struct psys_buf {
    void *ptr;
    size_t size;
    int fd;
    struct ipu_psys_buffer ioc;
};

static int alloc_psys_buf(int psys_fd, struct psys_buf *b, size_t size, uint32_t flags) {
    memset(b, 0, sizeof(*b));
    b->size = ALIGN_UP(size < 4096 ? 4096 : size, 4096);
    if (posix_memalign(&b->ptr, 4096, b->size) != 0) return -1;
    memset(b->ptr, 0, b->size);
    b->fd = -1;
    b->ioc.len = b->size;
    b->ioc.base.userptr = b->ptr;
    b->ioc.flags = flags | IPU_BUFFER_FLAG_USERPTR;
    b->ioc.bytes_used = (uint32_t)size;
    if (ioctl(psys_fd, IPU_IOC_GETBUF, &b->ioc) < 0) return -1;
    b->fd = b->ioc.base.fd;
    if (ioctl(psys_fd, IPU_IOC_MAPBUF, (unsigned long)b->fd) < 0) return -1;
    return 0;
}

static void free_psys_buf(int psys_fd, struct psys_buf *b) {
    if (b->fd >= 0) {
        ioctl(psys_fd, IPU_IOC_UNMAPBUF, (unsigned long)b->fd);
        ioctl(psys_fd, IPU_IOC_PUTBUF, &b->ioc);
        close(b->fd);
        b->fd = -1;
    }
    free(b->ptr);
    b->ptr = NULL;
}

static uint8_t *load_file(const char *p, size_t *sz) {
    FILE *f = fopen(p, "rb");
    if (!f) { perror(p); return NULL; }
    fseek(f, 0, SEEK_END);
    *sz = (size_t)ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *b = malloc(*sz);
    if (fread(b, 1, *sz, f) != *sz) { free(b); fclose(f); return NULL; }
    fclose(f);
    return b;
}

static void *load_pg_manifest(int psys_fd, uint32_t want_id, uint32_t *out_sz) {
    for (uint32_t idx = 0; idx < 32; idx++) {
        struct ipu_psys_manifest m = { .index = idx };
        if (ioctl(psys_fd, IPU_IOC_GET_MANIFEST, &m) < 0) {
            if (errno == EINVAL) break;
            continue;
        }
        if (!m.size) continue;
        void *mb = malloc(m.size);
        m.manifest = mb;
        if (ioctl(psys_fd, IPU_IOC_GET_MANIFEST, &m) == 0 &&
            ia_css_program_group_manifest_get_program_group_ID(mb) == want_id) {
            *out_sz = m.size;
            return mb;
        }
        free(mb);
    }
    return NULL;
}

static int set_ctrl(int fd, uint32_t id, int32_t val) {
    struct v4l2_control c = { .id = id, .value = val };
    return ioctl(fd, VIDIOC_S_CTRL, &c);
}

static int get_ctrl(int fd, uint32_t id, int32_t *val) {
    struct v4l2_control c = { .id = id };
    if (ioctl(fd, VIDIOC_G_CTRL, &c) < 0) return -1;
    *val = c.value;
    return 0;
}

/* Pack unpacked 16-bit BG10 (crop x0, y0) into IPU4P 51px/64B GRBG10 */
static void pack_raw10_51px64b(const uint16_t *src, uint32_t src_stride_px,
                               uint32_t x0, uint32_t y0,
                               uint32_t w, uint32_t h,
                               int blc_add, uint8_t *dst, uint32_t dst_stride) {
    uint32_t nblk = (w + 50) / 51;
    for (uint32_t y = 0; y < h; y++) {
        const uint16_t *srow = src + (y0 + y) * src_stride_px + x0;
        uint8_t *drow = dst + y * dst_stride;
        for (uint32_t bi = 0; bi < nblk; bi++) {
            uint64_t w64[8] = {0};
            uint32_t base = bi * 51;
            uint32_t cnt = (w - base < 51) ? (w - base) : 51;
            for (uint32_t k = 0; k < cnt; k++) {
                int sv = (int)(srow[base + k] & 0x3ff) + blc_add;
                if (sv < 0) sv = 0;
                else if (sv > 1023) sv = 1023;
                uint32_t bit = k * 10;
                uint32_t wi = bit >> 6;
                uint32_t bo = bit & 63;
                w64[wi] |= ((uint64_t)sv) << bo;
                if (bo > 54) w64[wi + 1] |= ((uint64_t)sv) >> (64 - bo);
            }
            memcpy(drow + bi * 64, w64, 64);
        }
    }
}

/* Convert 12-bit planar YUV420 (uint16_t 0..4095) to 8-bit NV12 */
static void yuv420p12_to_nv12(const uint16_t *src12, uint8_t *nv12,
                              uint32_t w, uint32_t h) {
    uint32_t ylen = w * h;
    uint32_t clen = (w / 2) * (h / 2);
    const uint16_t *ys = src12;
    const uint16_t *us = src12 + ylen;
    const uint16_t *vs = us + clen;
    for (uint32_t i = 0; i < ylen; i++) {
        uint32_t v = (ys[i] + 8) >> 4;
        nv12[i] = v > 255 ? 255 : (uint8_t)v;
    }
    uint8_t *uv = nv12 + ylen;
    for (uint32_t i = 0; i < clen; i++) {
        uint32_t u = (us[i] + 8) >> 4;
        uint32_t v = (vs[i] + 8) >> 4;
        uv[2 * i]     = u > 255 ? 255 : (uint8_t)u;
        uv[2 * i + 1] = v > 255 ? 255 : (uint8_t)v;
    }
}

struct v4l2_mmap_buf {
    void *ptr;
    size_t len;
};

int main(int argc, char **argv) {
    const char *video_dev = "/dev/video42";
    const char *sensor_dev = "/dev/v4l-subdev13";
    const char *cpf_path = "win-drv/extracted/OV5693_13P2BA540_ICL.cpf";
    const char *out_nv12 = "/tmp/live_ov5693.nv12";
    const char *out_yuv12 = NULL;
    uint32_t raw_w = 1296, raw_h = 972;
    uint32_t out_w = 1280, out_h = 960;
    uint32_t crop_x = 8, crop_y = 5; /* x even, y odd: BGGR -> GRBG */
    int nframes = 35;
    int blc_add = 0; /* pa_res->black_level (~64) is 12-bit == 16 in 10-bit */
    int do_flip = 1;
    int is_ov8865 = 0;

    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--rear")) {
            is_ov8865 = 1;
            sensor_dev = "/dev/v4l-subdev15";
            cpf_path = "win-drv/extracted/OV8865_XXX_CNL.cpf";
            out_nv12 = "/tmp/live_ov8865.nv12";
            raw_w = 1632; raw_h = 1224;
            out_w = 1600; out_h = 1200;
            crop_x = 16; crop_y = 11;
            blc_add = 0; /* check ov8865 native BLC first */
        } else if (!strcmp(argv[i], "--video") && i + 1 < argc) video_dev = argv[++i];
        else if (!strcmp(argv[i], "--sensor") && i + 1 < argc) sensor_dev = argv[++i];
        else if (!strcmp(argv[i], "--cpf") && i + 1 < argc) cpf_path = argv[++i];
        else if (!strcmp(argv[i], "--nv12") && i + 1 < argc) out_nv12 = argv[++i];
        else if (!strcmp(argv[i], "--yuv12") && i + 1 < argc) out_yuv12 = argv[++i];
        else if (!strcmp(argv[i], "--frames") && i + 1 < argc) nframes = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--raw-w") && i + 1 < argc) raw_w = (uint32_t)atoi(argv[++i]);
        else if (!strcmp(argv[i], "--raw-h") && i + 1 < argc) raw_h = (uint32_t)atoi(argv[++i]);
        else if (!strcmp(argv[i], "--out-w") && i + 1 < argc) out_w = (uint32_t)atoi(argv[++i]);
        else if (!strcmp(argv[i], "--out-h") && i + 1 < argc) out_h = (uint32_t)atoi(argv[++i]);
        else if (!strcmp(argv[i], "--crop-x") && i + 1 < argc) crop_x = (uint32_t)atoi(argv[++i]);
        else if (!strcmp(argv[i], "--crop-y") && i + 1 < argc) crop_y = (uint32_t)atoi(argv[++i]);
        else if (!strcmp(argv[i], "--blc-add") && i + 1 < argc) blc_add = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--no-flip")) do_flip = 0;
    }

    printf("SP7 Live ISYS->PSYS PG156+3A: %s (%ux%u -> crop(%u,%u) %ux%u) sensor=%s frames=%d blc_add=%d\n",
           is_ov8865 ? "OV8865 rear" : "OV5693 front",
           raw_w, raw_h, crop_x, crop_y, out_w, out_h, sensor_dev, nframes, blc_add);

    int sfd = open(sensor_dev, O_RDWR);
    if (sfd < 0) { perror(sensor_dev); return 1; }
    int vfd = open(video_dev, O_RDWR);
    if (vfd < 0) { perror(video_dev); return 1; }
    int psys_fd = open("/dev/ipu-psys0", O_RDWR);
    if (psys_fd < 0) { perror("/dev/ipu-psys0"); return 1; }

    /* Configure sensor flips & 30fps vblank */
    if (do_flip) {
        set_ctrl(sfd, V4L2_CID_HFLIP, 1);
        set_ctrl(sfd, V4L2_CID_VFLIP, 1);
    } else {
        set_ctrl(sfd, V4L2_CID_HFLIP, 0);
        set_ctrl(sfd, V4L2_CID_VFLIP, 0);
    }

    int32_t hblank = 0, vblank = 0;
    get_ctrl(sfd, V4L2_CID_HBLANK, &hblank);
    get_ctrl(sfd, V4L2_CID_VBLANK, &vblank);
    struct v4l2_ext_control pctrl = { .id = V4L2_CID_PIXEL_RATE };
    struct v4l2_ext_controls pctrls = { .count = 1, .controls = &pctrl };
    double pixel_rate = is_ov8865 ? 288000000.0 : 167680000.0;
    if (ioctl(sfd, VIDIOC_G_EXT_CTRLS, &pctrls) == 0 && pctrl.value64 > 0)
        pixel_rate = (double)pctrl.value64;

    uint32_t hts = raw_w + (uint32_t)hblank;
    if (!is_ov8865) {
        hts = 2688; /* OV5693 fixed PPL */
        int32_t want_vts = (int32_t)(pixel_rate / (hts * 30.0));
        if (want_vts > (int32_t)raw_h + 4) {
            set_ctrl(sfd, V4L2_CID_VBLANK, want_vts - (int32_t)raw_h);
            get_ctrl(sfd, V4L2_CID_VBLANK, &vblank);
        }
    }
    uint32_t vts = raw_h + (uint32_t)vblank;
    double line_us = (double)hts * 1e6 / pixel_rate;
    printf("Sensor timing: pixel_rate=%.2f MHz hts=%u vts=%u line=%.2f us (%.1f fps max)\n",
           pixel_rate * 1e-6, hts, vts, line_us, pixel_rate / ((double)hts * vts));

    /* Set initial moderate exposure & gain */
    set_ctrl(sfd, V4L2_CID_EXPOSURE, (int32_t)(vts * 3 / 4));
    set_ctrl(sfd, V4L2_CID_ANALOGUE_GAIN, is_ov8865 ? 256 : 32);

    /* Configure V4L2 capture node */
    struct v4l2_format fmt = {0};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = raw_w;
    fmt.fmt.pix.height = raw_h;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_SBGGR10;
    fmt.fmt.pix.field = V4L2_FIELD_NONE;
    if (ioctl(vfd, VIDIOC_S_FMT, &fmt) < 0) { perror("VIDIOC_S_FMT"); return 1; }
    uint32_t raw_stride_px = fmt.fmt.pix.bytesperline / 2;
    printf("V4L2 fmt: %ux%u bpl=%u (stride_px=%u) sizeimage=%u\n",
           fmt.fmt.pix.width, fmt.fmt.pix.height, fmt.fmt.pix.bytesperline,
           raw_stride_px, fmt.fmt.pix.sizeimage);

    struct v4l2_requestbuffers req = { .count = 4, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP };
    if (ioctl(vfd, VIDIOC_REQBUFS, &req) < 0) { perror("VIDIOC_REQBUFS"); return 1; }
    struct v4l2_mmap_buf vbufs[4] = {0};
    for (uint32_t i = 0; i < req.count; i++) {
        struct v4l2_buffer vb = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP, .index = i };
        if (ioctl(vfd, VIDIOC_QUERYBUF, &vb) < 0) { perror("VIDIOC_QUERYBUF"); return 1; }
        vbufs[i].len = vb.length;
        vbufs[i].ptr = mmap(NULL, vb.length, PROT_READ | PROT_WRITE, MAP_SHARED, vfd, vb.m.offset);
        if (vbufs[i].ptr == MAP_FAILED) { perror("mmap"); return 1; }
        if (ioctl(vfd, VIDIOC_QBUF, &vb) < 0) { perror("VIDIOC_QBUF"); return 1; }
    }

    /* Load PG 156 manifest & CPF */
    uint32_t msz = 0;
    void *mbuf = load_pg_manifest(psys_fd, 156, &msz);
    if (!mbuf) { fprintf(stderr, "Failed to load PG 156 manifest\n"); return 1; }
    uint64_t use_bm = 0x1d1f43fbfffdffdeULL;

    size_t csz = 0;
    uint8_t *cpf = load_file(cpf_path, &csz);
    if (!cpf) return 1;
    ia_binary_data aiqb = {0};
    for (size_t o = 0; o + 24 <= csz; o += 4)
        if (!memcmp(cpf + o, "AIQB", 4)) { aiqb.data = cpf + o; aiqb.size = *(uint32_t *)(cpf + o + 4); break; }
    if (!aiqb.data) { fprintf(stderr, "No AIQB in CPF\n"); return 1; }

    ia_cmc_t *cmc = ia_cmc_parser_init(&aiqb);
    ia_aiq *aiq = ia_aiq_init(&aiqb, NULL, NULL, 80, 60, 1, cmc, NULL);
    ia_isp_bxt *isp = ia_isp_bxt_init(&aiqb, NULL, 80, 60, 1, NULL);
    if (!cmc || !aiq || !isp) { fprintf(stderr, "AIQ/ISP init failed\n"); return 1; }

    ia_aiq_exposure_sensor_descriptor sdesc = {
        .pixel_clock_freq_mhz = (float)(pixel_rate * 1e-6),
        .pixel_periods_per_line = (uint16_t)hts,
        .line_periods_per_field = (uint16_t)vts,
        .line_periods_vertical_blanking = (uint16_t)vblank,
        .fine_integration_time_min = 0,
        .fine_integration_time_max_margin = 0,
        .coarse_integration_time_min = 2,
        .coarse_integration_time_max_margin = 4,
    };
    ia_aiq_frame_params fparams = {
        .cropped_image_width = (uint16_t)out_w, .cropped_image_height = (uint16_t)out_h,
        .horizontal_scaling_numerator = 1, .horizontal_scaling_denominator = 1,
        .vertical_scaling_numerator = 1, .vertical_scaling_denominator = 1,
    };
    ia_isp_bxt_resolution_info_t res = {
        (int)out_w, (int)out_h, 0, 0, 0, 0, (int)out_w, (int)out_h, 0, 0, 0, 0
    };
    ia_isp_bxt_run_kernels_t ks[] = {
        { 60000, ia_pal_uuid_isp_bxt_isl_inputcrop,        kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_norm_lin,             kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_blc,                  kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_gridbaseob,           kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_linearization,        kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_lsc,                  kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_dpc,                  kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_dpc_1_1,                  kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_disparity,            kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_applycorrection,      kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_vcsc_video,           kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_inputscalerv2,        kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_awbstatistics,        kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_af_awb_fr_statistics, kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_3a_ccm,               kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_aestatistics,         kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_pxl_crop_bayer_a,         kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_pxl_crop_yuv_a,           kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_wb,                   kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_rynr_splitter,        kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_rynr_collector,       kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_bnlm,                 kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_vcud,                 kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_demosaic,             kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_ccm,                  kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_acm,                  kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_vcr2,                 kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_csc,                  kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_gammatm,              kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_sc_iefd_v2,               kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_dvsstatistics,        kernel_disable, &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_xnr4_m,               kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_xnr4_mh,              kernel_enable,  &res, &res, {0}, {10, 10} },
        { 60000, ia_pal_uuid_isp_bxt_cropvideo,            kernel_enable,  &res, &res, {0}, {10, 10} },
    };
    ia_isp_bxt_program_group pg_spec = { sizeof(ks) / sizeof(ks[0]), ks, 0 };

    /* Allocate persistent PSYS buffers on first PAL run */
    struct psys_buf pg_buf = {0};
    struct psys_buf tbufs[16] = {0};
    struct ipu_psys_buffer cb[16] = {0};
    uint8_t nt = 0;
    int in_idx = -1, out_idx = -1;
    uint32_t in_rb = ((out_w + 50) / 51) * 64;
    uint32_t out_bytes = out_w * out_h * 3;
    int psys_inited = 0;

    uint8_t *nv12_buf = malloc(out_w * out_h * 3 / 2);
    uint8_t *stats_scratch = calloc(1, 512 * 1024);

    /* Start ISYS streaming */
    enum v4l2_buf_type btype = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(vfd, VIDIOC_STREAMON, &btype) < 0) { perror("VIDIOC_STREAMON"); return 1; }

    double t_stream_start = 0;
    double sum_dq = 0, sum_pack = 0, sum_3a = 0, sum_hw = 0, sum_dec = 0, sum_nv12 = 0;
    int bench_n = 0;
    int cur_exp = -1, cur_gain = -1;

    for (int f = 0; f < nframes; f++) {
        double t0 = now_ms();
        struct v4l2_buffer vb = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP };
        if (ioctl(vfd, VIDIOC_DQBUF, &vb) < 0) { perror("VIDIOC_DQBUF"); break; }
        double t1 = now_ms();
        if (f == 2) t_stream_start = t1;

        /* Run 3A + PAL */
        ia_aiq_ae_input_params ae_in = {
            .num_exposures = 1, .frame_use = ia_aiq_frame_use_preview,
            .flash_mode = ia_aiq_flash_mode_off,
            .operation_mode = ia_aiq_ae_operation_mode_automatic,
            .metering_mode = ia_aiq_ae_metering_mode_evaluative,
            .priority_mode = ia_aiq_ae_priority_mode_normal,
            .flicker_reduction_mode = ia_aiq_ae_flicker_reduction_off,
            .sensor_descriptor = &sdesc,
        };
        ia_aiq_ae_results *ae_res = NULL;
        ia_aiq_ae_run(aiq, &ae_in, &ae_res);

        ia_aiq_awb_input_params awb_in = {
            .frame_use = ia_aiq_frame_use_preview,
            .scene_mode = ia_aiq_awb_operation_mode_auto,
        };
        ia_aiq_awb_results *awb_res = NULL;
        ia_aiq_awb_run(aiq, &awb_in, &awb_res);

        ia_aiq_gbce_input_params gbce_in = {
            .gbce_level = ia_aiq_gbce_level_use_tuning,
            .tone_map_level = ia_aiq_tone_map_level_default,
            .frame_use = ia_aiq_frame_use_preview,
            .ev_shift = 0.0f,
        };
        ia_aiq_gbce_results *gbce_res = NULL;
        ia_aiq_gbce_run(aiq, &gbce_in, &gbce_res);

        ia_aiq_pa_input_params pa_in = {
            .awb_results = awb_res,
            .exposure_params = ae_res->exposures[0].exposure,
        };
        ia_aiq_pa_results *pa_res = NULL;
        ia_aiq_pa_run(aiq, &pa_in, &pa_res);

        ia_aiq_sa_input_params sa_in = {
            .sensor_frame_params = &fparams,
            .awb_results = awb_res,
            .frame_use = ia_aiq_frame_use_preview,
        };
        ia_aiq_sa_results *sa_res = NULL;
        ia_aiq_sa_run(aiq, &sa_in, &sa_res);

        /* Apply AE exposure & gain to live sensor */
        int exp_lines = ae_res->exposures[0].sensor_exposure->coarse_integration_time;
        if (exp_lines <= 0)
            exp_lines = (int)lrint(ae_res->exposures[0].exposure->exposure_time_us / line_us);
        if (exp_lines < 2) exp_lines = 2;
        if (exp_lines > (int)vts - 4) exp_lines = (int)vts - 4;

        float again = ae_res->exposures[0].exposure->analog_gain;
        if (again < 1.0f) again = 1.0f;
        int gain_reg;
        if (is_ov8865) {
            gain_reg = (int)lrintf(again * 128.0f);
            if (gain_reg < 128) gain_reg = 128;
            if (gain_reg > 2047) gain_reg = 2047;
        } else {
            gain_reg = (int)lrintf(again * 16.0f);
            if (gain_reg < 16) gain_reg = 16;
            if (gain_reg > 248) gain_reg = 248;
        }
        if (exp_lines != cur_exp) {
            set_ctrl(sfd, V4L2_CID_EXPOSURE, exp_lines);
            cur_exp = exp_lines;
        }
        if (gain_reg != cur_gain) {
            set_ctrl(sfd, V4L2_CID_ANALOGUE_GAIN, gain_reg);
            cur_gain = gain_reg;
        }

        ia_isp_bxt_input_params isp_in = {
            .sensor_frame_params = &fparams,
            .awb_results = awb_res,
            .gbce_results = gbce_res,
            .ae_results = ae_res,
            .pa_results = pa_res,
            .sa_results = sa_res,
            .program_group = &pg_spec,
            .media_format = media_format_legacy,
        };
        ia_binary_data pal = {0};
        ia_isp_bxt_run(isp, &isp_in, &pal);

        ipu_pg_die_fragment_desc_t fd = { (uint16_t)out_w, (uint16_t)out_h, 0, 0 };
        ipu_pg_die_t die = _ipu_pg_die_init_with_kernel_bitmap(&pal, (156u << 16), 1, &fd, use_bm, NULL);
        uint32_t pgsz = ipu_pg_die_sizeof_process_group(die);

        if (!psys_inited) {
            if (alloc_psys_buf(psys_fd, &pg_buf, pgsz, IPU_BUFFER_FLAG_INPUT) < 0) {
                fprintf(stderr, "alloc pg_buf failed\n"); return 1;
            }
            ia_binary_data pg_bin0 = { pg_buf.ptr, pgsz };
            ipu_pg_die_create_process_group(die, &pg_bin0);
            ia_css_process_group_t *pg0 = pg_buf.ptr;
            nt = ia_css_process_group_get_terminal_count(pg0);
            for (uint8_t i = 0; i < nt; i++) {
                ia_css_terminal_t *term = ia_css_process_group_get_terminal(pg0, i);
                uint16_t mi = term->tm_index;
                if (term->terminal_type == IA_CSS_TERMINAL_TYPE_DATA_IN) {
                    in_idx = i;
                    alloc_psys_buf(psys_fd, &tbufs[i], in_rb * out_h, IPU_BUFFER_FLAG_INPUT);
                } else if (term->terminal_type == IA_CSS_TERMINAL_TYPE_DATA_OUT) {
                    out_idx = i;
                    alloc_psys_buf(psys_fd, &tbufs[i], out_bytes, IPU_BUFFER_FLAG_OUTPUT);
                } else {
                    uint32_t psz = 0;
                    ipu_pg_die_get_terminal_payload_size(die, &pg_bin0, mi, &psz);
                    int is_out = (term->terminal_type == IA_CSS_TERMINAL_TYPE_PARAM_CACHED_OUT ||
                                  term->terminal_type == IA_CSS_TERMINAL_TYPE_PARAM_SPATIAL_OUT);
                    alloc_psys_buf(psys_fd, &tbufs[i], psz ? psz : 4096,
                                   is_out ? IPU_BUFFER_FLAG_OUTPUT : IPU_BUFFER_FLAG_INPUT);
                }
                cb[i] = tbufs[i].ioc;
            }
            psys_inited = 1;
            printf("Persistent PSYS PG 156 buffers allocated: pgsz=%u nt=%u in=%d out=%d\n",
                   pgsz, nt, in_idx, out_idx);
        }

        double t2 = now_ms();

        /* Pack raw frame into persistent DATA_IN buffer */
        pack_raw10_51px64b((const uint16_t *)vbufs[vb.index].ptr, raw_stride_px,
                           crop_x, crop_y, out_w, out_h, blc_add,
                           (uint8_t *)tbufs[in_idx].ptr, in_rb);
        double t3 = now_ms();

        /* Return V4L2 buffer immediately while PSYS runs! */
        if (ioctl(vfd, VIDIOC_QBUF, &vb) < 0) { perror("VIDIOC_QBUF"); break; }

        /* Populate PG and encode parameter terminals into persistent buffers */
        memset(pg_buf.ptr, 0, pgsz);
        ia_binary_data pg_bin = { pg_buf.ptr, pgsz };
        ipu_pg_die_create_process_group(die, &pg_bin);
        ia_css_process_group_t *pg = pg_buf.ptr;
        ia_css_process_group_set_fragment_state(pg, 0);
        ia_css_process_group_set_fragment_limit(pg, 1);

        for (uint8_t i = 0; i < nt; i++) {
            ia_css_terminal_t *term = ia_css_process_group_get_terminal(pg, i);
            uint16_t mi = term->tm_index;
            if (term->terminal_type == IA_CSS_TERMINAL_TYPE_DATA_IN) {
                ia_css_data_terminal_t *dt = (void *)term;
                ia_css_frame_descriptor_t *fdesc = ia_css_data_terminal_get_frame_descriptor(dt);
                fdesc->frame_format_type = IA_CSS_DATA_FORMAT_BAYER_GRBG;
                fdesc->dimension[0] = (uint16_t)out_w; fdesc->dimension[1] = (uint16_t)out_h;
                fdesc->stride[0] = in_rb; fdesc->bpp = 10; fdesc->bpe = 10; fdesc->plane_count = 1;
                ia_css_fragment_descriptor_t *frd = ia_css_data_terminal_get_fragment_descriptor(dt, 0);
                frd->dimension[0] = (uint16_t)out_w; frd->dimension[1] = (uint16_t)out_h;
                ia_css_frame_t *fr = ia_css_data_terminal_get_frame(dt);
                fr->buffer_state = IA_CSS_BUFFER_FULL; fr->access_type = IA_CSS_ACCESS_READ;
                fr->pointer_state = IA_CSS_POINTER_VALID; fr->access_scope = IA_CSS_ACCESS_PUBLIC;
                fr->data_bytes = in_rb * out_h;
            } else if (term->terminal_type == IA_CSS_TERMINAL_TYPE_DATA_OUT) {
                ia_css_data_terminal_t *dt = (void *)term;
                ia_css_frame_descriptor_t *fdesc = ia_css_data_terminal_get_frame_descriptor(dt);
                fdesc->frame_format_type = IA_CSS_DATA_FORMAT_YUV420;
                fdesc->dimension[0] = (uint16_t)out_w; fdesc->dimension[1] = (uint16_t)out_h;
                fdesc->stride[0] = out_w * 2; fdesc->bpp = 16; fdesc->bpe = 16; fdesc->plane_count = 3;
                fdesc->plane_offsets[0] = 0;
                fdesc->plane_offsets[1] = out_w * out_h * 2;
                fdesc->plane_offsets[2] = out_w * out_h * 2 + (out_w / 2) * (out_h / 2) * 2;
                ia_css_fragment_descriptor_t *frd = ia_css_data_terminal_get_fragment_descriptor(dt, 0);
                frd->dimension[0] = (uint16_t)out_w; frd->dimension[1] = (uint16_t)out_h;
                ia_css_frame_t *fr = ia_css_data_terminal_get_frame(dt);
                fr->buffer_state = IA_CSS_BUFFER_EMPTY; fr->access_type = IA_CSS_ACCESS_WRITE;
                fr->pointer_state = IA_CSS_POINTER_VALID; fr->access_scope = IA_CSS_ACCESS_PUBLIC;
                fr->data_bytes = out_bytes;
            } else {
                ia_binary_data pay = { tbufs[i].ptr, tbufs[i].size };
                ipu_pg_die_encode_terminal_payload(die, &pg_bin, mi, &pay, 0);
            }
        }

        double t4 = now_ms();
        struct ipu_psys_command cmd = {
            .issue_id = 156 + (uint64_t)f,
            .user_token = 0x50000000ULL + (uint64_t)f,
            .priority = IPU_PSYS_CMD_PRIORITY_HIGH,
            .pg_manifest = mbuf,
            .buffers = cb,
            .pg = pg_buf.fd,
            .pg_manifest_size = msz,
            .bufcount = nt,
            .frame_counter = (uint32_t)(f + 1),
        };
        if (ioctl(psys_fd, IPU_IOC_QCMD, &cmd) < 0) { perror("IPU_IOC_QCMD"); break; }
        struct pollfd pfd = { .fd = psys_fd, .events = POLLIN };
        if (poll(&pfd, 1, 3000) <= 0) { fprintf(stderr, "PSYS poll timeout on frame %d\n", f); break; }
        struct ipu_psys_event ev = {0};
        ioctl(psys_fd, IPU_IOC_DQEVENT, &ev);
        double t5 = now_ms();

        /* Decode 3A stats & feed into ia_aiq */
        for (uint8_t i = 0; i < nt; i++) {
            ia_css_terminal_t *term = ia_css_process_group_get_terminal(pg, i);
            if (term->terminal_type == IA_CSS_TERMINAL_TYPE_PARAM_CACHED_OUT ||
                term->terminal_type == IA_CSS_TERMINAL_TYPE_PARAM_SPATIAL_OUT) {
                ia_binary_data pay = { tbufs[i].ptr, tbufs[i].ioc.bytes_used };
                ipu_pg_die_decode_terminal_payload_cached(die, &pg_bin, term->tm_index, &pay);
            }
        }
        ia_binary_data stats_bin = { stats_scratch, 512 * 1024 };
        if (ipu_pg_die_serialize_decode_cache(die, &stats_bin) == 0 && stats_bin.size > 0) {
            ia_isp_bxt_statistics_query_results_t qr = {0};
            if (ia_isp_bxt_statistics_query(isp, &stats_bin, &qr) == 0 && qr.rgbs_grid) {
                ia_aiq_rgbs_grid *rgbs = NULL;
                ia_aiq_grid *ir_grid = NULL;
                if (ia_isp_bxt_statistics_convert_awb_from_binary_v2(
                        isp, &stats_bin, NULL, ae_res, &rgbs, &ir_grid) == 0 && rgbs) {
                    const ia_aiq_rgbs_grid *rgbs_arr[1] = { rgbs };
                    ia_aiq_statistics_input_params_v1 sin = {
                        .frame_id = (uint64_t)(f + 1),
                        .frame_timestamp = (uint64_t)(f + 1) * 33333ULL,
                        .frame_ae_parameters = ae_res,
                        .rgbs_grids = rgbs_arr,
                        .num_rgbs_grids = 1,
                        .external_histograms = NULL,
                        .num_external_histograms = 0,
                        .frame_pa_parameters = pa_res,
                        .awb_results = awb_res,
                    };
                    ia_aiq_statistics_set_v1(aiq, &sin);
                }
            }
        }
        double t6 = now_ms();

        /* Convert 12-bit YUV420 to 8-bit NV12 */
        yuv420p12_to_nv12((const uint16_t *)tbufs[out_idx].ptr, nv12_buf, out_w, out_h);
        double t7 = now_ms();

        if (f >= 2) {
            sum_dq += (t1 - t0);
            sum_3a += (t2 - t1) + (t4 - t3);
            sum_pack += (t3 - t2);
            sum_hw += (t5 - t4);
            sum_dec += (t6 - t5);
            sum_nv12 += (t7 - t6);
            bench_n++;
        }

        if (f == 0 || f == 5 || f == 15 || f == nframes - 1 || (f % 10 == 0)) {
            uint64_t ysum = 0;
            for (uint32_t i = 0; i < out_w * out_h; i++) ysum += nv12_buf[i];
            double ymean = (double)ysum / (out_w * out_h);
            printf("f=%02d err=%u exp=%4d(%5dus) gain=%3d(%.2fx) cct=%4uK conv=%d Ymean=%.1f | dq=%.1f pack=%.1f 3a=%.1f hw=%.1f dec=%.1f nv12=%.1f ms\n",
                   f, ev.error, exp_lines, ae_res->exposures[0].exposure->exposure_time_us,
                   gain_reg, again, awb_res->cct_estimate, ae_res->exposures[0].converged,
                   ymean, t1 - t0, t3 - t2, (t2 - t1) + (t4 - t3), t5 - t4, t6 - t5, t7 - t6);
        }

        if (f == nframes - 1) {
            if (out_nv12) {
                FILE *of = fopen(out_nv12, "wb");
                if (of) {
                    fwrite(nv12_buf, 1, out_w * out_h * 3 / 2, of);
                    fclose(of);
                    printf("Saved NV12 -> %s (%ux%u)\n", out_nv12, out_w, out_h);
                }
            }
            if (out_yuv12) {
                FILE *of = fopen(out_yuv12, "wb");
                if (of) {
                    fwrite(tbufs[out_idx].ptr, 1, out_bytes, of);
                    fclose(of);
                    printf("Saved YUV420p12 -> %s\n", out_yuv12);
                }
            }
        }

        ipu_pg_die_destroy(die);
    }

    double t_stream_end = now_ms();
    ioctl(vfd, VIDIOC_STREAMOFF, &btype);

    if (bench_n > 0) {
        double fps = bench_n * 1000.0 / (t_stream_end - t_stream_start);
        double proc_ms = (sum_pack + sum_3a + sum_hw + sum_dec + sum_nv12) / bench_n;
        printf("\n=== SUMMARY (%d steady frames) ===\n", bench_n);
        printf("Sustained FPS: %.2f fps (active processing %.2f ms/frame = %.1f fps ceiling)\n",
               fps, proc_ms, 1000.0 / proc_ms);
        printf("Avg breakdown: dq=%.2fms pack=%.2fms 3a+enc=%.2fms hw_psys=%.2fms dec3a=%.2fms nv12=%.2fms\n",
               sum_dq / bench_n, sum_pack / bench_n, sum_3a / bench_n,
               sum_hw / bench_n, sum_dec / bench_n, sum_nv12 / bench_n);
    }

    for (uint8_t i = 0; i < nt; i++) free_psys_buf(psys_fd, &tbufs[i]);
    free_psys_buf(psys_fd, &pg_buf);
    for (uint32_t i = 0; i < req.count; i++) munmap(vbufs[i].ptr, vbufs[i].len);
    free(nv12_buf); free(stats_scratch); free(mbuf); free(cpf);
    ia_isp_bxt_deinit(isp); ia_aiq_deinit(aiq); ia_cmc_parser_deinit(cmc);
    close(psys_fd); close(vfd); close(sfd);
    return 0;
}
