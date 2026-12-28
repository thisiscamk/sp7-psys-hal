/*
 * sp7-camd: Surface Pro 7 Intel IPU4P Hardware-ISP PipeWire Camera Daemon
 *
 * Exposes the Surface Pro 7 front (OV5693) and rear (OV8865) cameras as
 * native on-demand PipeWire Video/Source nodes powered by the Intel IPU4P
 * hardware PSYS ISP (PG 156) and closed-loop hardware 3A (AE/AWB/PA/SA/GBCE).
 *
 * Sensors, ISYS, and PSYS are opened ONLY while a PipeWire client is actively
 * streaming, and closed immediately when all clients disconnect.
 */

#define _GNU_SOURCE
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/media.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include <pipewire/pipewire.h>
#include <spa/param/buffers.h>
#include <spa/param/video/format-utils.h>
#include <spa/pod/builder.h>
#include <spa/buffer/meta.h>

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
#define PG156_KBM      0x1d1f43fbfffdffdeULL
#define MAX_MODES      4

/* v4l2loopback >= 0.13 private client-usage event ABI */
#define V4L2LOOPBACK_EVENT_BASE    (V4L2_EVENT_PRIVATE_START)
#define V4L2LOOPBACK_EVENT_OFFSET  0x08E00000
#define V4L2_EVENT_PRI_CLIENT_USAGE \
    (V4L2LOOPBACK_EVENT_BASE + V4L2LOOPBACK_EVENT_OFFSET + 1)

struct v4l2_event_client_usage {
    uint32_t count;
};

#define LOG(fmt, ...) fprintf(stderr, "[sp7-camd] " fmt "\n", ##__VA_ARGS__)

static volatile sig_atomic_t g_quit = 0;

struct cam_mode {
    uint32_t out_w, out_h;
    uint32_t raw_w, raw_h;
    uint32_t crop_x, crop_y; /* x even, y odd: BGGR -> GRBG */
};

static const struct cam_mode front_modes[] = {
    { 1280,  960, 1296,  972,   8,   5 }, /* 4:3 full FOV (default) */
    { 1280,  720, 1296,  972,   8, 125 }, /* 16:9 720p */
    { 1920, 1080, 2592, 1944, 336, 433 }, /* 16:9 1080p native */
};

static const struct cam_mode rear_modes[] = {
    { 1600, 1200, 1632, 1224,  16,  11 }, /* 4:3 full FOV (default) */
    { 1280,  720, 1632, 1224, 176, 251 }, /* 16:9 720p */
};

struct hw_paths {
    char media_dev[64];
    char capture_dev[64];
    char be_soc_dev[64];
    char front_sensor_dev[64];
    char front_sensor_name[64];
    char front_csi_dev[64];
    char front_csi_name[64];
    char rear_sensor_dev[64];
    char rear_sensor_name[64];
    char rear_csi_dev[64];
    char rear_csi_name[64];
    char rear_vcm_dev[64];
    char rear_vcm_name[64];
};

struct app_ctx;

struct cam_stream {
    struct app_ctx *app;
    int id; /* 0 = front, 1 = rear */
    const char *label;
    const char *node_name;
    const char *node_desc;
    const char *node_nick;
    const char *cpf_path;
    const struct cam_mode *modes;
    int nmodes;
    bool is_ov8865;

    struct pw_stream *stream;
    struct spa_hook stream_listener;
    struct spa_source *trigger_ev;
    struct spa_video_info_raw video_info;

    /* Optional legacy V4L2 loopback bridge (/dev/video60 or /dev/video61) */
    const char *v4l2_dev;
    int v4l2_fd;
    uint32_t v4l2_w, v4l2_h;

    /* Protected by app->mgr_mtx */
    bool want_pw;
    bool want_v4l2;
    int selected_mode;
    uint32_t config_gen;

    /* Double-buffered NV12 delivery to PipeWire thread */
    pthread_mutex_t frame_mtx;
    uint8_t *frame_buf[2];
    size_t frame_cap;
    size_t frame_size;
    uint32_t frame_w, frame_h;
    int ready_idx;
    bool frame_ready;
    uint64_t frame_seq;
    int64_t frame_pts;
};

struct app_ctx {
    struct hw_paths hw;
    const char *cpf_dir;

    struct pw_thread_loop *loop;
    struct pw_context *context;
    struct pw_core *core;
    struct spa_hook core_listener;

    struct cam_stream cams[2];

    pthread_mutex_t mgr_mtx;
    pthread_cond_t mgr_cond;
    pthread_t mgr_tid;
    bool mgr_started;
    pthread_t v4l2_tid;
    bool v4l2_mon_started;
};

static int64_t now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + (int64_t)ts.tv_nsec;
}

/* ---------- Hardware discovery via /sys/class/video4linux ---------- */

static int find_v4l_dev(const char *match, bool exact, char *dev_out, size_t dev_sz,
                        char *name_out, size_t name_sz) {
    DIR *d = opendir("/sys/class/video4linux");
    if (!d) return -1;
    struct dirent *de;
    size_t plen = strlen(match);
    int found = -1;
    while ((de = readdir(d)) != NULL) {
        if (de->d_name[0] == '.') continue;
        char p[320], buf[128] = {0};
        snprintf(p, sizeof(p), "/sys/class/video4linux/%s/name", de->d_name);
        FILE *f = fopen(p, "r");
        if (!f) continue;
        if (fgets(buf, sizeof(buf), f)) {
            buf[strcspn(buf, "\r\n")] = '\0';
            bool ok = exact
                ? (strcmp(buf, match) == 0)
                : (strncmp(buf, match, plen) == 0 && (buf[plen] == '\0' || buf[plen] == ' '));
            if (ok) {
                snprintf(dev_out, dev_sz, "/dev/%.50s", de->d_name);
                if (name_out) snprintf(name_out, name_sz, "%s", buf);
                found = 0;
                fclose(f);
                break;
            }
        }
        fclose(f);
    }
    closedir(d);
    return found;
}

static int find_ipu_media_dev(char *out, size_t sz) {
    for (int i = 0; i < 8; i++) {
        char p[64];
        snprintf(p, sizeof(p), "/dev/media%d", i);
        int fd = open(p, O_RDWR);
        if (fd < 0) continue;
        struct media_device_info info = {0};
        if (ioctl(fd, MEDIA_IOC_DEVICE_INFO, &info) == 0) {
            if (strstr(info.driver, "ipu") || strstr(info.model, "ipu")) {
                snprintf(out, sz, "%s", p);
                close(fd);
                return 0;
            }
        }
        close(fd);
    }
    return -1;
}

static int discover_hardware(struct hw_paths *hw) {
    memset(hw, 0, sizeof(*hw));
    if (find_ipu_media_dev(hw->media_dev, sizeof(hw->media_dev)) < 0) {
        LOG("ERROR: Could not find Intel IPU /dev/media* device");
        return -1;
    }
    if (find_v4l_dev("Intel IPU4 BE SOC capture 0", true,
                     hw->capture_dev, sizeof(hw->capture_dev), NULL, 0) < 0) {
        LOG("ERROR: Could not find Intel IPU4 BE SOC capture 0 video device");
        return -1;
    }
    if (find_v4l_dev("Intel IPU4 CSI2 BE SOC", true,
                     hw->be_soc_dev, sizeof(hw->be_soc_dev), NULL, 0) < 0) {
        LOG("ERROR: Could not find Intel IPU4 CSI2 BE SOC subdev");
        return -1;
    }
    find_v4l_dev("ov5693", false, hw->front_sensor_dev, sizeof(hw->front_sensor_dev),
                 hw->front_sensor_name, sizeof(hw->front_sensor_name));
    find_v4l_dev("Intel IPU4 CSI-2 2", true, hw->front_csi_dev, sizeof(hw->front_csi_dev),
                 hw->front_csi_name, sizeof(hw->front_csi_name));
    find_v4l_dev("ov8865", false, hw->rear_sensor_dev, sizeof(hw->rear_sensor_dev),
                 hw->rear_sensor_name, sizeof(hw->rear_sensor_name));
    find_v4l_dev("Intel IPU4 CSI-2 0", true, hw->rear_csi_dev, sizeof(hw->rear_csi_dev),
                 hw->rear_csi_name, sizeof(hw->rear_csi_name));
    find_v4l_dev("dw9719", false, hw->rear_vcm_dev, sizeof(hw->rear_vcm_dev),
                 hw->rear_vcm_name, sizeof(hw->rear_vcm_name));

    LOG("Discovered HW: media=%s cap=%s be_soc=%s",
        hw->media_dev, hw->capture_dev, hw->be_soc_dev);
    LOG("  Front: %s (%s) -> %s (%s)",
        hw->front_sensor_name, hw->front_sensor_dev, hw->front_csi_name, hw->front_csi_dev);
    LOG("  Rear:  %s (%s) -> %s (%s)%s%s%s",
        hw->rear_sensor_name, hw->rear_sensor_dev, hw->rear_csi_name, hw->rear_csi_dev,
        hw->rear_vcm_dev[0] ? " + VCM " : "",
        hw->rear_vcm_dev[0] ? hw->rear_vcm_name : "",
        hw->rear_vcm_dev[0] ? "" : " (fixed focus)");
    if (hw->rear_vcm_dev[0])
        LOG("  Rear VCM subdev: %s (%s)", hw->rear_vcm_name, hw->rear_vcm_dev);
    return 0;
}

/* ---------- Pure-C Media Controller & Subdev Configuration ---------- */

static int media_find_entity(int mfd, const char *name, struct media_entity_desc *out) {
    struct media_entity_desc ed = {0};
    ed.id = MEDIA_ENT_ID_FLAG_NEXT;
    while (ioctl(mfd, MEDIA_IOC_ENUM_ENTITIES, &ed) == 0) {
        if (strcmp(ed.name, name) == 0) {
            *out = ed;
            return 0;
        }
        ed.id |= MEDIA_ENT_ID_FLAG_NEXT;
    }
    return -1;
}

static void media_reset_all_links(int mfd) {
    struct media_entity_desc ed = {0};
    ed.id = MEDIA_ENT_ID_FLAG_NEXT;
    while (ioctl(mfd, MEDIA_IOC_ENUM_ENTITIES, &ed) == 0) {
        if (ed.links > 0) {
            struct media_pad_desc *pads = calloc(ed.pads ? ed.pads : 1, sizeof(*pads));
            struct media_link_desc *links = calloc(ed.links, sizeof(*links));
            struct media_links_enum le = {
                .entity = ed.id, .pads = pads, .links = links
            };
            if (ioctl(mfd, MEDIA_IOC_ENUM_LINKS, &le) == 0) {
                for (uint32_t i = 0; i < ed.links; i++) {
                    if ((links[i].flags & MEDIA_LNK_FL_ENABLED) &&
                        !(links[i].flags & MEDIA_LNK_FL_IMMUTABLE)) {
                        links[i].flags &= ~MEDIA_LNK_FL_ENABLED;
                        ioctl(mfd, MEDIA_IOC_SETUP_LINK, &links[i]);
                    }
                }
            }
            free(pads);
            free(links);
        }
        ed.id |= MEDIA_ENT_ID_FLAG_NEXT;
    }
}

static int media_enable_link(int mfd, const char *src_name, uint16_t src_pad,
                             const char *dst_name, uint16_t dst_pad) {
    struct media_entity_desc src_ed = {0}, dst_ed = {0};
    if (media_find_entity(mfd, src_name, &src_ed) < 0 ||
        media_find_entity(mfd, dst_name, &dst_ed) < 0) {
        LOG("ERROR: media entity not found: %s or %s", src_name, dst_name);
        return -1;
    }
    struct media_pad_desc *pads = calloc(src_ed.pads ? src_ed.pads : 1, sizeof(*pads));
    struct media_link_desc *links = calloc(src_ed.links ? src_ed.links : 1, sizeof(*links));
    struct media_links_enum le = { .entity = src_ed.id, .pads = pads, .links = links };
    int rc = -1;
    if (ioctl(mfd, MEDIA_IOC_ENUM_LINKS, &le) == 0) {
        for (uint32_t i = 0; i < src_ed.links; i++) {
            if (links[i].source.entity == src_ed.id &&
                links[i].source.index == src_pad &&
                links[i].sink.entity == dst_ed.id &&
                links[i].sink.index == dst_pad) {
                links[i].flags |= MEDIA_LNK_FL_ENABLED;
                rc = ioctl(mfd, MEDIA_IOC_SETUP_LINK, &links[i]);
                if (rc < 0)
                    LOG("ERROR: MEDIA_IOC_SETUP_LINK %s:%u->%s:%u failed: %s",
                        src_name, src_pad, dst_name, dst_pad, strerror(errno));
                break;
            }
        }
    }
    free(pads);
    free(links);
    return rc;
}

static int subdev_set_fmt(const char *dev, uint32_t pad, uint32_t w, uint32_t h, uint32_t code) {
    int fd = open(dev, O_RDWR);
    if (fd < 0) { LOG("ERROR: open %s: %s", dev, strerror(errno)); return -1; }
    struct v4l2_subdev_format fmt = {0};
    fmt.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    fmt.pad = pad;
    fmt.format.width = w;
    fmt.format.height = h;
    fmt.format.code = code;
    fmt.format.field = V4L2_FIELD_NONE;
    int rc = ioctl(fd, VIDIOC_SUBDEV_S_FMT, &fmt);
    if (rc < 0) LOG("ERROR: VIDIOC_SUBDEV_S_FMT %s pad %u: %s", dev, pad, strerror(errno));
    close(fd);
    return rc;
}

static int subdev_set_crop(const char *dev, uint32_t pad, uint32_t w, uint32_t h) {
    int fd = open(dev, O_RDWR);
    if (fd < 0) return -1;
    struct v4l2_subdev_selection sel = {0};
    sel.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    sel.pad = pad;
    sel.target = V4L2_SEL_TGT_CROP;
    sel.r.left = 0; sel.r.top = 0; sel.r.width = w; sel.r.height = h;
    int rc = ioctl(fd, VIDIOC_SUBDEV_S_SELECTION, &sel);
    close(fd);
    return rc;
}

static int configure_isys_pipeline(const struct hw_paths *hw, bool is_rear,
                                   uint32_t raw_w, uint32_t raw_h) {
    const char *sensor_name = is_rear ? hw->rear_sensor_name : hw->front_sensor_name;
    const char *sensor_dev  = is_rear ? hw->rear_sensor_dev  : hw->front_sensor_dev;
    const char *csi_name    = is_rear ? hw->rear_csi_name    : hw->front_csi_name;
    const char *csi_dev     = is_rear ? hw->rear_csi_dev     : hw->front_csi_dev;

    int mfd = open(hw->media_dev, O_RDWR);
    if (mfd < 0) { LOG("ERROR: open %s: %s", hw->media_dev, strerror(errno)); return -1; }

    media_reset_all_links(mfd);
    int rc = 0;
    rc |= media_enable_link(mfd, sensor_name, 0, csi_name, 0);
    rc |= media_enable_link(mfd, csi_name, 1, "Intel IPU4 CSI2 BE SOC", 0);
    rc |= media_enable_link(mfd, "Intel IPU4 CSI2 BE SOC", 8, "Intel IPU4 BE SOC capture 0", 0);
    close(mfd);
    if (rc != 0) return -1;

    uint32_t code = MEDIA_BUS_FMT_SBGGR10_1X10;
    rc |= subdev_set_fmt(sensor_dev, 0, raw_w, raw_h, code);
    rc |= subdev_set_fmt(csi_dev, 0, raw_w, raw_h, code);
    rc |= subdev_set_fmt(csi_dev, 1, raw_w, raw_h, code);
    rc |= subdev_set_fmt(hw->be_soc_dev, 0, raw_w, raw_h, code);
    rc |= subdev_set_fmt(hw->be_soc_dev, 8, raw_w, raw_h, code);
    subdev_set_crop(hw->be_soc_dev, 8, raw_w, raw_h);
    return rc;
}

/* ---------- PSYS & Pixel Processing Helpers ---------- */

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
    if (!f) { LOG("ERROR: open %s: %s", p, strerror(errno)); return NULL; }
    fseek(f, 0, SEEK_END);
    *sz = (size_t)ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *b = malloc(*sz);
    if (!b || fread(b, 1, *sz, f) != *sz) { free(b); fclose(f); return NULL; }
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

static void pack_raw10_51px64b(const uint16_t *src, uint32_t src_stride_px,
                               uint32_t x0, uint32_t y0,
                               uint32_t w, uint32_t h,
                               uint8_t *dst, uint32_t dst_stride) {
    uint32_t nblk = (w + 50) / 51;
    for (uint32_t y = 0; y < h; y++) {
        const uint16_t *srow = src + (y0 + y) * src_stride_px + x0;
        uint8_t *drow = dst + y * dst_stride;
        for (uint32_t bi = 0; bi < nblk; bi++) {
            uint64_t w64[8] = {0};
            uint32_t base = bi * 51;
            uint32_t cnt = (w - base < 51) ? (w - base) : 51;
            for (uint32_t k = 0; k < cnt; k++) {
                uint32_t v = srow[base + k] & 0x3ffU;
                uint32_t bit = k * 10;
                uint32_t wi = bit >> 6;
                uint32_t bo = bit & 63;
                w64[wi] |= ((uint64_t)v) << bo;
                if (bo > 54) w64[wi + 1] |= ((uint64_t)v) >> (64 - bo);
            }
            memcpy(drow + bi * 64, w64, 64);
        }
    }
}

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

static void nv12_to_yuyv(const uint8_t *nv12, uint8_t *yuyv, uint32_t w, uint32_t h) {
    const uint8_t *yp = nv12;
    const uint8_t *uvp = nv12 + (size_t)w * h;
    for (uint32_t y = 0; y < h; y++) {
        const uint8_t *yrow = yp + (size_t)y * w;
        const uint8_t *uvrow = uvp + (size_t)(y >> 1) * w;
        uint8_t *dst = yuyv + (size_t)y * w * 2;
        for (uint32_t x = 0; x < w; x += 2) {
            dst[2 * x]     = yrow[x];
            dst[2 * x + 1] = uvrow[x];
            dst[2 * x + 2] = yrow[x + 1];
            dst[2 * x + 3] = uvrow[x + 1];
        }
    }
}

static const char *af_status_str(ia_aiq_af_status st) {
    switch (st) {
    case ia_aiq_af_status_idle:            return "idle";
    case ia_aiq_af_status_local_search:    return "local_search";
    case ia_aiq_af_status_extended_search: return "extended_search";
    case ia_aiq_af_status_success:         return "success";
    case ia_aiq_af_status_fail:            return "fail";
    case ia_aiq_af_status_depth_search:    return "depth_search";
    default:                               return "unknown";
    }
}

/* ---------- Hardware Streaming Session (runs on manager thread) ---------- */

struct v4l2_mmap_buf {
    void *ptr;
    size_t len;
};

static void run_camera_session(struct app_ctx *app, struct cam_stream *cam,
                               int mode_idx, uint32_t start_gen) {
    const struct cam_mode *m = &cam->modes[mode_idx];
    const char *sensor_dev = cam->is_ov8865 ? app->hw.rear_sensor_dev : app->hw.front_sensor_dev;
    char cpf_full[512];
    snprintf(cpf_full, sizeof(cpf_full), "%s/%s", app->cpf_dir, cam->cpf_path);

    LOG("Starting %s stream: %ux%u (raw %ux%u crop %u,%u)",
        cam->label, m->out_w, m->out_h, m->raw_w, m->raw_h, m->crop_x, m->crop_y);

    if (configure_isys_pipeline(&app->hw, cam->is_ov8865, m->raw_w, m->raw_h) < 0) {
        LOG("ERROR: ISYS pipeline configuration failed for %s", cam->label);
        usleep(200000);
        return;
    }

    int sfd = open(sensor_dev, O_RDWR);
    int vfd = open(app->hw.capture_dev, O_RDWR);
    int psys_fd = open("/dev/ipu-psys0", O_RDWR);
    int vcm_fd = (cam->is_ov8865 && app->hw.rear_vcm_dev[0])
        ? open(app->hw.rear_vcm_dev, O_RDWR) : -1;
    if (sfd < 0 || vfd < 0 || psys_fd < 0) {
        LOG("ERROR: Failed to open device(s) sfd=%d vfd=%d psys=%d (%s)",
            sfd, vfd, psys_fd, strerror(errno));
        if (vcm_fd >= 0) close(vcm_fd);
        if (sfd >= 0) close(sfd);
        if (vfd >= 0) close(vfd);
        if (psys_fd >= 0) close(psys_fd);
        usleep(200000);
        return;
    }

    int32_t cur_lens_pos = 220;
    if (vcm_fd >= 0) {
        if (get_ctrl(vcm_fd, V4L2_CID_FOCUS_ABSOLUTE, &cur_lens_pos) < 0)
            cur_lens_pos = 220;
        LOG("Rear AF active on %s (initial focus=%d)", app->hw.rear_vcm_dev, cur_lens_pos);
    }

    /* Configure sensor flips (180 deg mount) and 30fps timing */
    set_ctrl(sfd, V4L2_CID_HFLIP, 1);
    set_ctrl(sfd, V4L2_CID_VFLIP, 1);

    int32_t hblank = 0, vblank = 0;
    get_ctrl(sfd, V4L2_CID_HBLANK, &hblank);
    get_ctrl(sfd, V4L2_CID_VBLANK, &vblank);
    struct v4l2_ext_control pctrl = { .id = V4L2_CID_PIXEL_RATE };
    struct v4l2_ext_controls pctrls = { .count = 1, .controls = &pctrl };
    double pixel_rate = cam->is_ov8865 ? 288000000.0 : 167680000.0;
    if (ioctl(sfd, VIDIOC_G_EXT_CTRLS, &pctrls) == 0 && pctrl.value64 > 0)
        pixel_rate = (double)pctrl.value64;

    uint32_t hts = m->raw_w + (uint32_t)hblank;
    if (!cam->is_ov8865) {
        hts = 2688;
        int32_t want_vts = (int32_t)(pixel_rate / (hts * 30.0));
        if (want_vts > (int32_t)m->raw_h + 4) {
            set_ctrl(sfd, V4L2_CID_VBLANK, want_vts - (int32_t)m->raw_h);
            get_ctrl(sfd, V4L2_CID_VBLANK, &vblank);
        }
    }
    uint32_t vts = m->raw_h + (uint32_t)vblank;
    double line_us = (double)hts * 1e6 / pixel_rate;

    set_ctrl(sfd, V4L2_CID_EXPOSURE, (int32_t)(vts * 3 / 4));
    set_ctrl(sfd, V4L2_CID_ANALOGUE_GAIN, cam->is_ov8865 ? 256 : 48);

    struct v4l2_format fmt = {0};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = m->raw_w;
    fmt.fmt.pix.height = m->raw_h;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_SBGGR10;
    fmt.fmt.pix.field = V4L2_FIELD_NONE;
    if (ioctl(vfd, VIDIOC_S_FMT, &fmt) < 0) {
        LOG("ERROR: VIDIOC_S_FMT failed: %s", strerror(errno));
        close(psys_fd); close(vfd); close(sfd);
        return;
    }
    uint32_t raw_stride_px = fmt.fmt.pix.bytesperline / 2;

    struct v4l2_requestbuffers req = {
        .count = 4, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP
    };
    struct v4l2_mmap_buf vbufs[4] = {0};
    uint32_t n_vbufs = 0;
    if (ioctl(vfd, VIDIOC_REQBUFS, &req) < 0) {
        LOG("ERROR: VIDIOC_REQBUFS failed: %s", strerror(errno));
        close(psys_fd); close(vfd); close(sfd);
        return;
    }
    for (uint32_t i = 0; i < req.count && i < 4; i++) {
        struct v4l2_buffer vb = {
            .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP, .index = i
        };
        if (ioctl(vfd, VIDIOC_QUERYBUF, &vb) < 0) break;
        vbufs[i].len = vb.length;
        vbufs[i].ptr = mmap(NULL, vb.length, PROT_READ | PROT_WRITE, MAP_SHARED, vfd, vb.m.offset);
        if (vbufs[i].ptr == MAP_FAILED) { vbufs[i].ptr = NULL; break; }
        n_vbufs++;
        ioctl(vfd, VIDIOC_QBUF, &vb);
    }

    uint32_t msz = 0;
    void *mbuf = load_pg_manifest(psys_fd, 156, &msz);
    size_t csz = 0;
    uint8_t *cpf = load_file(cpf_full, &csz);
    ia_binary_data aiqb = {0};
    if (cpf) {
        for (size_t o = 0; o + 24 <= csz; o += 4) {
            if (!memcmp(cpf + o, "AIQB", 4)) {
                aiqb.data = cpf + o;
                aiqb.size = *(uint32_t *)(cpf + o + 4);
                break;
            }
        }
    }
    ia_cmc_t *cmc = aiqb.data ? ia_cmc_parser_init(&aiqb) : NULL;
    ia_aiq *aiq = cmc ? ia_aiq_init(&aiqb, NULL, NULL, 80, 60, 1, cmc, NULL) : NULL;
    ia_isp_bxt *isp = aiqb.data ? ia_isp_bxt_init(&aiqb, NULL, 80, 60, 1, NULL) : NULL;
    uint64_t fidx = 0;

    if (!mbuf || !cmc || !aiq || !isp || n_vbufs < 2) {
        LOG("ERROR: PSYS/3A/V4L2 init failed for %s", cam->label);
        goto cleanup;
    }

    ia_aiq_exposure_sensor_descriptor sdesc = {
        .pixel_clock_freq_mhz = (float)(pixel_rate * 1e-6),
        .pixel_periods_per_line = (uint16_t)hts,
        .line_periods_per_field = (uint16_t)vts,
        .line_periods_vertical_blanking = (uint16_t)vblank,
        .coarse_integration_time_min = 2,
        .coarse_integration_time_max_margin = 4,
    };
    ia_aiq_frame_params fparams = {
        .cropped_image_width = (uint16_t)m->out_w,
        .cropped_image_height = (uint16_t)m->out_h,
        .horizontal_scaling_numerator = 1, .horizontal_scaling_denominator = 1,
        .vertical_scaling_numerator = 1, .vertical_scaling_denominator = 1,
    };
    ia_isp_bxt_resolution_info_t res = {
        (int)m->out_w, (int)m->out_h, {0, 0, 0, 0},
        (int)m->out_w, (int)m->out_h, {0, 0, 0, 0}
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

    struct psys_buf pg_buf = {0};
    struct psys_buf tbufs[16] = {0};
    struct ipu_psys_buffer cb[16] = {0};
    uint8_t nt = 0;
    int in_idx = -1, out_idx = -1;
    uint32_t in_rb = ((m->out_w + 50) / 51) * 64;
    uint32_t out_bytes = m->out_w * m->out_h * 3;
    size_t nv12_bytes = (size_t)m->out_w * m->out_h * 3 / 2;
    size_t yuyv_bytes = (size_t)m->out_w * m->out_h * 2;
    bool psys_inited = false;
    uint8_t *stats_scratch = calloc(1, 512 * 1024);
    uint8_t *yuyv_buf = (cam->v4l2_fd >= 0 && m->out_w == cam->v4l2_w && m->out_h == cam->v4l2_h)
        ? malloc(yuyv_bytes) : NULL;

    /* Ensure staging buffers are large enough */
    pthread_mutex_lock(&cam->frame_mtx);
    if (cam->frame_cap < nv12_bytes) {
        free(cam->frame_buf[0]);
        free(cam->frame_buf[1]);
        cam->frame_buf[0] = malloc(nv12_bytes);
        cam->frame_buf[1] = malloc(nv12_bytes);
        cam->frame_cap = nv12_bytes;
    }
    cam->frame_w = m->out_w;
    cam->frame_h = m->out_h;
    cam->frame_size = nv12_bytes;
    cam->frame_ready = false;
    pthread_mutex_unlock(&cam->frame_mtx);

    enum v4l2_buf_type btype = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(vfd, VIDIOC_STREAMON, &btype) < 0) {
        LOG("ERROR: VIDIOC_STREAMON failed: %s", strerror(errno));
        free(yuyv_buf);
        free(stats_scratch);
        goto cleanup;
    }

    int cur_exp = -1, cur_gain = -1;
    int write_idx = 0;
    uint64_t lens_move_start_us = (uint64_t)(now_ns() / 1000LL);
    ia_aiq_af_results *last_af_res = NULL;
    int last_af_status = -1;
    bool af_triggered = false;

    while (!g_quit) {
        /* Check if stream stopped or mode changed */
        pthread_mutex_lock(&app->mgr_mtx);
        bool keep_pw = cam->want_pw;
        bool keep_v4l2 = cam->want_v4l2;
        int want_mode = keep_pw ? cam->selected_mode : 0;
        bool keep = (keep_pw || keep_v4l2) && (want_mode == mode_idx) && (cam->config_gen == start_gen);
        pthread_mutex_unlock(&app->mgr_mtx);
        if (!keep) break;

        struct pollfd vpfd = { .fd = vfd, .events = POLLIN };
        int pr = poll(&vpfd, 1, 150);
        if (pr == 0) continue;
        if (pr < 0) {
            if (errno == EINTR) continue;
            LOG("ERROR: V4L2 poll failed: %s", strerror(errno));
            break;
        }

        struct v4l2_buffer vb = {
            .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP
        };
        if (ioctl(vfd, VIDIOC_DQBUF, &vb) < 0) {
            if (errno == EAGAIN || errno == EINTR) continue;
            LOG("ERROR: VIDIOC_DQBUF failed: %s", strerror(errno));
            break;
        }
        uint64_t frame_ts_us = (uint64_t)(now_ns() / 1000LL);

        /* 3A + PAL */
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

        /* Apply exposure & analog gain */
        int exp_lines = ae_res->exposures[0].sensor_exposure->coarse_integration_time;
        if (exp_lines <= 0)
            exp_lines = (int)lrint(ae_res->exposures[0].exposure->exposure_time_us / line_us);
        if (exp_lines < 2) exp_lines = 2;
        if (exp_lines > (int)vts - 4) exp_lines = (int)vts - 4;

        float again = ae_res->exposures[0].exposure->analog_gain;
        if (again < 1.0f) again = 1.0f;
        int gain_reg = cam->is_ov8865
            ? (int)lrintf(again * 128.0f)
            : (int)lrintf(again * 16.0f);
        if (cam->is_ov8865) {
            if (gain_reg < 128) gain_reg = 128;
            if (gain_reg > 2047) gain_reg = 2047;
        } else {
            if (gain_reg < 16) gain_reg = 16;
            if (gain_reg > 248) gain_reg = 248;
        }
        if (exp_lines != cur_exp) { set_ctrl(sfd, V4L2_CID_EXPOSURE, exp_lines); cur_exp = exp_lines; }
        if (gain_reg != cur_gain) { set_ctrl(sfd, V4L2_CID_ANALOGUE_GAIN, gain_reg); cur_gain = gain_reg; }

        /* Continuous autofocus on rear camera (DW9719 VCM + PG 156 AF stats) */
        if (vcm_fd >= 0 && fidx >= 4) {
            bool do_trigger = (!af_triggered && fidx == 4);
            ia_aiq_af_input_params af_in = {
                .frame_use = ia_aiq_frame_use_continuous,
                .lens_position = cur_lens_pos,
                .lens_movement_start_timestamp = lens_move_start_us,
                .focus_mode = ia_aiq_af_operation_mode_auto,
                .focus_range = ia_aiq_af_range_extended,
                .focus_metering_mode = ia_aiq_af_metering_mode_auto,
                .flash_mode = ia_aiq_flash_mode_off,
                .focus_rect = NULL,
                .manual_focus_parameters = NULL,
                .trigger_new_search = do_trigger,
            };
            if (do_trigger) af_triggered = true;
            ia_aiq_af_results *af_res = NULL;
            if (ia_aiq_af_run(aiq, &af_in, &af_res) == ia_err_none && af_res) {
                last_af_res = af_res;
                int target = cur_lens_pos;
                if (af_res->lens_driver_action == ia_aiq_lens_driver_action_move_to_unit)
                    target = af_res->next_lens_position;
                else if (af_res->lens_driver_action == ia_aiq_lens_driver_action_move_by_units)
                    target = cur_lens_pos + af_res->next_lens_position;
                if (target < 0) target = 0;
                if (target > 1023) target = 1023;
                if (target != cur_lens_pos) {
                    if (set_ctrl(vcm_fd, V4L2_CID_FOCUS_ABSOLUTE, target) == 0) {
                        cur_lens_pos = target;
                        lens_move_start_us = (uint64_t)(now_ns() / 1000LL);
                    }
                }
                if ((int)af_res->status != last_af_status) {
                    LOG("Rear AF status=%s lens=%d dist=%umm",
                        af_status_str(af_res->status), cur_lens_pos,
                        (unsigned)af_res->current_focus_distance);
                    last_af_status = (int)af_res->status;
                }
            }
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

        ipu_pg_die_fragment_desc_t fd = { (uint16_t)m->out_w, (uint16_t)m->out_h, 0, 0 };
        ipu_pg_die_t die = _ipu_pg_die_init_with_kernel_bitmap(&pal, (156u << 16), 1, &fd, PG156_KBM, NULL);
        uint32_t pgsz = ipu_pg_die_sizeof_process_group(die);

        if (!psys_inited) {
            if (alloc_psys_buf(psys_fd, &pg_buf, pgsz, IPU_BUFFER_FLAG_INPUT) < 0) {
                ipu_pg_die_destroy(die);
                ioctl(vfd, VIDIOC_QBUF, &vb);
                break;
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
                    alloc_psys_buf(psys_fd, &tbufs[i], in_rb * m->out_h, IPU_BUFFER_FLAG_INPUT);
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
            psys_inited = true;
        }

        pack_raw10_51px64b((const uint16_t *)vbufs[vb.index].ptr, raw_stride_px,
                           m->crop_x, m->crop_y, m->out_w, m->out_h,
                           (uint8_t *)tbufs[in_idx].ptr, in_rb);
        ioctl(vfd, VIDIOC_QBUF, &vb);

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
                fdesc->dimension[0] = (uint16_t)m->out_w; fdesc->dimension[1] = (uint16_t)m->out_h;
                fdesc->stride[0] = in_rb; fdesc->bpp = 10; fdesc->bpe = 10; fdesc->plane_count = 1;
                ia_css_fragment_descriptor_t *frd = ia_css_data_terminal_get_fragment_descriptor(dt, 0);
                frd->dimension[0] = (uint16_t)m->out_w; frd->dimension[1] = (uint16_t)m->out_h;
                ia_css_frame_t *fr = ia_css_data_terminal_get_frame(dt);
                fr->buffer_state = IA_CSS_BUFFER_FULL; fr->access_type = IA_CSS_ACCESS_READ;
                fr->pointer_state = IA_CSS_POINTER_VALID; fr->access_scope = IA_CSS_ACCESS_PUBLIC;
                fr->data_bytes = in_rb * m->out_h;
            } else if (term->terminal_type == IA_CSS_TERMINAL_TYPE_DATA_OUT) {
                ia_css_data_terminal_t *dt = (void *)term;
                ia_css_frame_descriptor_t *fdesc = ia_css_data_terminal_get_frame_descriptor(dt);
                fdesc->frame_format_type = IA_CSS_DATA_FORMAT_YUV420;
                fdesc->dimension[0] = (uint16_t)m->out_w; fdesc->dimension[1] = (uint16_t)m->out_h;
                fdesc->stride[0] = m->out_w * 2; fdesc->bpp = 16; fdesc->bpe = 16; fdesc->plane_count = 3;
                fdesc->plane_offsets[0] = 0;
                fdesc->plane_offsets[1] = m->out_w * m->out_h * 2;
                fdesc->plane_offsets[2] = m->out_w * m->out_h * 2 + (m->out_w / 2) * (m->out_h / 2) * 2;
                ia_css_fragment_descriptor_t *frd = ia_css_data_terminal_get_fragment_descriptor(dt, 0);
                frd->dimension[0] = (uint16_t)m->out_w; frd->dimension[1] = (uint16_t)m->out_h;
                ia_css_frame_t *fr = ia_css_data_terminal_get_frame(dt);
                fr->buffer_state = IA_CSS_BUFFER_EMPTY; fr->access_type = IA_CSS_ACCESS_WRITE;
                fr->pointer_state = IA_CSS_POINTER_VALID; fr->access_scope = IA_CSS_ACCESS_PUBLIC;
                fr->data_bytes = out_bytes;
            } else {
                ia_binary_data pay = { tbufs[i].ptr, tbufs[i].size };
                ipu_pg_die_encode_terminal_payload(die, &pg_bin, mi, &pay, 0);
            }
        }

        struct ipu_psys_command cmd = {
            .issue_id = 156 + fidx,
            .user_token = 0x60000000ULL + fidx,
            .priority = IPU_PSYS_CMD_PRIORITY_HIGH,
            .pg_manifest = mbuf,
            .buffers = cb,
            .pg = pg_buf.fd,
            .pg_manifest_size = msz,
            .bufcount = nt,
            .frame_counter = (uint32_t)(fidx + 1),
        };
        if (ioctl(psys_fd, IPU_IOC_QCMD, &cmd) < 0) {
            LOG("ERROR: IPU_IOC_QCMD failed: %s", strerror(errno));
            ipu_pg_die_destroy(die);
            break;
        }
        struct pollfd ppfd = { .fd = psys_fd, .events = POLLIN };
        if (poll(&ppfd, 1, 2000) <= 0) {
            LOG("ERROR: PSYS poll timeout");
            ipu_pg_die_destroy(die);
            break;
        }
        struct ipu_psys_event ev = {0};
        ioctl(psys_fd, IPU_IOC_DQEVENT, &ev);

        /* Decode 3A stats & feed back to ia_aiq */
        if (ev.error == 0) {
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
                    ia_aiq_af_grid *af_grid = NULL;
                    const ia_aiq_af_grid *af_arr[1] = { NULL };
                    unsigned int num_af = 0;
                    if (vcm_fd >= 0 && qr.af_grid &&
                        ia_isp_bxt_statistics_convert_af_from_binary(isp, &stats_bin, &af_grid) == 0 &&
                        af_grid) {
                        af_arr[0] = af_grid;
                        num_af = 1;
                    }
                    if (ia_isp_bxt_statistics_convert_awb_from_binary_v2(
                            isp, &stats_bin, NULL, ae_res, &rgbs, &ir_grid) == 0 && rgbs) {
                        const ia_aiq_rgbs_grid *rgbs_arr[1] = { rgbs };
                        ia_aiq_statistics_input_params_v1 sin = {
                            .frame_id = fidx + 1,
                            .frame_timestamp = frame_ts_us > 33333ULL ? frame_ts_us - 33333ULL : frame_ts_us,
                            .frame_ae_parameters = ae_res,
                            .frame_af_parameters = last_af_res,
                            .rgbs_grids = rgbs_arr,
                            .num_rgbs_grids = 1,
                            .af_grids = num_af ? af_arr : NULL,
                            .num_af_grids = num_af,
                            .external_histograms = NULL,
                            .num_external_histograms = 0,
                            .frame_pa_parameters = pa_res,
                            .awb_results = awb_res,
                        };
                        ia_aiq_statistics_set_v1(aiq, &sin);
                    }
                }
            }

            /* Convert to NV12 into back staging buffer & notify PipeWire thread */
            yuv420p12_to_nv12((const uint16_t *)tbufs[out_idx].ptr,
                              cam->frame_buf[write_idx], m->out_w, m->out_h);

            if (yuyv_buf && keep_v4l2) {
                nv12_to_yuyv(cam->frame_buf[write_idx], yuyv_buf, m->out_w, m->out_h);
                ssize_t wr = write(cam->v4l2_fd, yuyv_buf, yuyv_bytes);
                (void)wr;
            }

            if (keep_pw) {
                pthread_mutex_lock(&cam->frame_mtx);
                cam->ready_idx = write_idx;
                cam->frame_ready = true;
                cam->frame_seq = fidx;
                cam->frame_pts = now_ns();
                pthread_mutex_unlock(&cam->frame_mtx);
                write_idx ^= 1;

                pw_loop_signal_event(pw_thread_loop_get_loop(app->loop), cam->trigger_ev);
            }
        }

        ipu_pg_die_destroy(die);
        fidx++;
    }

    ioctl(vfd, VIDIOC_STREAMOFF, &btype);
    for (uint8_t i = 0; i < nt; i++) free_psys_buf(psys_fd, &tbufs[i]);
    free_psys_buf(psys_fd, &pg_buf);
    free(yuyv_buf);
    free(stats_scratch);

cleanup:
    for (uint32_t i = 0; i < n_vbufs; i++)
        if (vbufs[i].ptr) munmap(vbufs[i].ptr, vbufs[i].len);
    if (isp) ia_isp_bxt_deinit(isp);
    if (aiq) ia_aiq_deinit(aiq);
    if (cmc) ia_cmc_parser_deinit(cmc);
    free(mbuf);
    free(cpf);
    if (vcm_fd >= 0) close(vcm_fd);
    close(psys_fd);
    close(vfd);
    close(sfd);
    LOG("Stopped %s stream (%llu frames delivered)", cam->label, (unsigned long long)fidx);
}

static void *hw_manager_thread(void *arg) {
    struct app_ctx *app = arg;
    while (!g_quit) {
        pthread_mutex_lock(&app->mgr_mtx);
        int active = -1;
        int mode_idx = 0;
        uint32_t gen = 0;
        while (!g_quit) {
            for (int i = 0; i < 2; i++) {
                if (app->cams[i].want_pw || app->cams[i].want_v4l2) {
                    active = i;
                    mode_idx = app->cams[i].want_pw ? app->cams[i].selected_mode : 0;
                    gen = app->cams[i].config_gen;
                    break;
                }
            }
            if (active >= 0) break;
            pthread_cond_wait(&app->mgr_cond, &app->mgr_mtx);
        }
        pthread_mutex_unlock(&app->mgr_mtx);

        if (g_quit || active < 0) break;
        run_camera_session(app, &app->cams[active], mode_idx, gen);
    }
    return NULL;
}

/* ---------- Optional On-Demand Legacy V4L2 Loopback Bridge ---------- */

static int init_v4l2_bridge(struct cam_stream *cam) {
    cam->v4l2_fd = -1;
    if (!cam->v4l2_dev || !cam->v4l2_dev[0]) return -1;

    int fd = open(cam->v4l2_dev, O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        if (errno != ENOENT)
            LOG("V4L2 bridge %s unavailable: %s", cam->v4l2_dev, strerror(errno));
        return -1;
    }

    struct v4l2_capability cap = {0};
    if (ioctl(fd, VIDIOC_QUERYCAP, &cap) < 0 ||
        strcmp((const char *)cap.driver, "v4l2 loopback") != 0) {
        LOG("Skipping %s (not a v4l2loopback device)", cam->v4l2_dev);
        close(fd);
        return -1;
    }

    uint32_t w = cam->modes[0].out_w;
    uint32_t h = cam->modes[0].out_h;
    struct v4l2_format fmt = {0};
    fmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    fmt.fmt.pix.width = w;
    fmt.fmt.pix.height = h;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
    fmt.fmt.pix.field = V4L2_FIELD_NONE;
    fmt.fmt.pix.bytesperline = w * 2;
    fmt.fmt.pix.sizeimage = w * h * 2;
    if (ioctl(fd, VIDIOC_S_FMT, &fmt) < 0) {
        LOG("ERROR: V4L2 bridge VIDIOC_S_FMT %s failed: %s", cam->v4l2_dev, strerror(errno));
        close(fd);
        return -1;
    }

    struct v4l2_streamparm parm = {0};
    parm.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    parm.parm.output.timeperframe.numerator = 1;
    parm.parm.output.timeperframe.denominator = 30;
    ioctl(fd, VIDIOC_S_PARM, &parm);

    /* Prime 1 black YUYV frame so exclusive_caps=1 exposes VIDEO_CAPTURE */
    size_t frame_bytes = (size_t)w * h * 2;
    uint8_t *blank = malloc(frame_bytes);
    if (blank) {
        for (size_t i = 0; i < frame_bytes; i += 2) {
            blank[i] = 16;
            blank[i + 1] = 128;
        }
        ssize_t wr = write(fd, blank, frame_bytes);
        (void)wr;
        free(blank);
    }

    struct v4l2_event_subscription sub = {
        .type = V4L2_EVENT_PRI_CLIENT_USAGE,
        .flags = V4L2_EVENT_SUB_FL_SEND_INITIAL,
    };
    if (ioctl(fd, VIDIOC_SUBSCRIBE_EVENT, &sub) < 0) {
        LOG("WARNING: %s does not support V4L2_EVENT_PRI_CLIENT_USAGE (%s); disabling bridge",
            cam->v4l2_dev, strerror(errno));
        close(fd);
        return -1;
    }

    cam->v4l2_fd = fd;
    cam->v4l2_w = w;
    cam->v4l2_h = h;
    LOG("Registered on-demand V4L2 bridge: %s -> %s (YUYV %ux%u)",
        cam->label, cam->v4l2_dev, w, h);
    return 0;
}

static void *v4l2_monitor_thread(void *arg) {
    struct app_ctx *app = arg;
    while (!g_quit) {
        struct pollfd pfds[2];
        int cam_idx[2];
        nfds_t nfds = 0;
        for (int i = 0; i < 2; i++) {
            if (app->cams[i].v4l2_fd >= 0) {
                pfds[nfds].fd = app->cams[i].v4l2_fd;
                pfds[nfds].events = POLLPRI;
                pfds[nfds].revents = 0;
                cam_idx[nfds] = i;
                nfds++;
            }
        }
        if (nfds == 0) break;

        int pr = poll(pfds, nfds, 200);
        if (pr <= 0) continue;

        for (nfds_t k = 0; k < nfds; k++) {
            if (!(pfds[k].revents & POLLPRI)) continue;
            struct cam_stream *cam = &app->cams[cam_idx[k]];
            struct v4l2_event ev = {0};
            if (ioctl(cam->v4l2_fd, VIDIOC_DQEVENT, &ev) == 0 &&
                ev.type == V4L2_EVENT_PRI_CLIENT_USAGE) {
                uint32_t cnt = ((struct v4l2_event_client_usage *)&ev.u)->count;
                bool want = (cnt > 0);
                pthread_mutex_lock(&app->mgr_mtx);
                if (cam->want_v4l2 != want) {
                    cam->want_v4l2 = want;
                    LOG("%s V4L2 bridge (%s): client %s (count=%u)",
                        cam->label, cam->v4l2_dev, want ? "connected" : "disconnected", cnt);
                    pthread_cond_broadcast(&app->mgr_cond);
                }
                pthread_mutex_unlock(&app->mgr_mtx);
            }
        }
    }
    return NULL;
}

/* ---------- PipeWire Stream Callbacks (run on pw_thread_loop thread) ---------- */

static void on_trigger_event(void *userdata, uint64_t count) {
    (void)count;
    struct cam_stream *cam = userdata;
    if (cam->stream && pw_stream_get_state(cam->stream, NULL) == PW_STREAM_STATE_STREAMING) {
        if (pw_stream_is_driving(cam->stream))
            pw_stream_trigger_process(cam->stream);
    }
}

static void on_process(void *userdata) {
    struct cam_stream *cam = userdata;
    struct pw_buffer *b = pw_stream_dequeue_buffer(cam->stream);
    if (!b) return;

    struct spa_buffer *buf = b->buffer;
    uint8_t *dst = buf->datas[0].data;
    if (!dst) {
        pw_stream_queue_buffer(cam->stream, b);
        return;
    }

    pthread_mutex_lock(&cam->frame_mtx);
    size_t sz = cam->frame_size;
    uint32_t stride = cam->frame_w;
    if (cam->frame_ready && sz <= buf->datas[0].maxsize) {
        memcpy(dst, cam->frame_buf[cam->ready_idx], sz);
        buf->datas[0].chunk->offset = 0;
        buf->datas[0].chunk->stride = (int32_t)stride;
        buf->datas[0].chunk->size = (uint32_t)sz;
        buf->datas[0].chunk->flags = 0;

        struct spa_meta_header *h = spa_buffer_find_meta_data(buf, SPA_META_Header, sizeof(*h));
        if (h) {
            h->pts = cam->frame_pts;
            h->dts_offset = 0;
            h->seq = cam->frame_seq;
            h->flags = 0;
        }
    } else {
        /* First tick before frame 0: output black NV12 */
        size_t ylen = (size_t)cam->video_info.size.width * cam->video_info.size.height;
        size_t total = ylen * 3 / 2;
        if (total <= buf->datas[0].maxsize) {
            memset(dst, 0, ylen);
            memset(dst + ylen, 128, total - ylen);
            buf->datas[0].chunk->offset = 0;
            buf->datas[0].chunk->stride = (int32_t)cam->video_info.size.width;
            buf->datas[0].chunk->size = (uint32_t)total;
            buf->datas[0].chunk->flags = 0;
        }
    }
    pthread_mutex_unlock(&cam->frame_mtx);

    pw_stream_queue_buffer(cam->stream, b);
}

static void on_state_changed(void *userdata, enum pw_stream_state old,
                             enum pw_stream_state state, const char *error) {
    struct cam_stream *cam = userdata;
    struct app_ctx *app = cam->app;
    LOG("%s stream state: %s -> %s%s%s",
        cam->label,
        pw_stream_state_as_string(old),
        pw_stream_state_as_string(state),
        error ? " error=" : "",
        error ? error : "");

    pthread_mutex_lock(&app->mgr_mtx);
    bool want = (state == PW_STREAM_STATE_STREAMING);
    if (cam->want_pw != want) {
        cam->want_pw = want;
        pthread_cond_broadcast(&app->mgr_cond);
    }
    pthread_mutex_unlock(&app->mgr_mtx);
}

static void on_param_changed(void *userdata, uint32_t id, const struct spa_pod *param) {
    struct cam_stream *cam = userdata;
    struct app_ctx *app = cam->app;
    if (!param || id != SPA_PARAM_Format) return;

    struct spa_video_info_raw info = {0};
    if (spa_format_video_raw_parse(param, &info) < 0) return;

    int chosen = 0;
    for (int i = 0; i < cam->nmodes; i++) {
        if (cam->modes[i].out_w == info.size.width &&
            cam->modes[i].out_h == info.size.height) {
            chosen = i;
            break;
        }
    }
    cam->video_info = info;
    uint32_t w = cam->modes[chosen].out_w;
    uint32_t h = cam->modes[chosen].out_h;
    uint32_t frame_bytes = w * h * 3 / 2;

    LOG("%s negotiated format: NV12 %ux%u (mode %d)", cam->label, w, h, chosen);

    pthread_mutex_lock(&app->mgr_mtx);
    if (cam->selected_mode != chosen) {
        cam->selected_mode = chosen;
        cam->config_gen++;
        pthread_cond_broadcast(&app->mgr_cond);
    }
    pthread_mutex_unlock(&app->mgr_mtx);

    uint8_t buf[1024];
    struct spa_pod_builder b = SPA_POD_BUILDER_INIT(buf, sizeof(buf));
    const struct spa_pod *params[2];
    params[0] = spa_pod_builder_add_object(
        &b, SPA_TYPE_OBJECT_ParamBuffers, SPA_PARAM_Buffers,
        SPA_PARAM_BUFFERS_buffers, SPA_POD_CHOICE_RANGE_Int(4, 2, 8),
        SPA_PARAM_BUFFERS_blocks,  SPA_POD_Int(1),
        SPA_PARAM_BUFFERS_size,    SPA_POD_Int((int32_t)frame_bytes),
        SPA_PARAM_BUFFERS_stride,  SPA_POD_Int((int32_t)w),
        SPA_PARAM_BUFFERS_align,   SPA_POD_Int(16),
        SPA_PARAM_BUFFERS_dataType, SPA_POD_CHOICE_FLAGS_Int((1 << SPA_DATA_MemFd) | (1 << SPA_DATA_MemPtr)));
    params[1] = spa_pod_builder_add_object(
        &b, SPA_TYPE_OBJECT_ParamMeta, SPA_PARAM_Meta,
        SPA_PARAM_META_type, SPA_POD_Id(SPA_META_Header),
        SPA_PARAM_META_size, SPA_POD_Int((int32_t)sizeof(struct spa_meta_header)));

    pw_stream_update_params(cam->stream, params, 2);
}

static const struct pw_stream_events stream_events = {
    PW_VERSION_STREAM_EVENTS,
    .state_changed = on_state_changed,
    .param_changed = on_param_changed,
    .process = on_process,
};

static int init_camera_stream(struct app_ctx *app, struct cam_stream *cam) {
    pthread_mutex_init(&cam->frame_mtx, NULL);
    cam->trigger_ev = pw_loop_add_event(pw_thread_loop_get_loop(app->loop),
                                        on_trigger_event, cam);

    struct pw_properties *props = pw_properties_new(
        PW_KEY_MEDIA_TYPE, "Video",
        PW_KEY_MEDIA_CATEGORY, "Capture",
        PW_KEY_MEDIA_CLASS, "Video/Source",
        PW_KEY_MEDIA_ROLE, "Camera",
        PW_KEY_NODE_NAME, cam->node_name,
        PW_KEY_NODE_DESCRIPTION, cam->node_desc,
        PW_KEY_NODE_NICK, cam->node_nick,
        PW_KEY_DEVICE_API, "ipu4p-psys",
        "node.pause-on-idle", "true",
        NULL);

    cam->stream = pw_stream_new(app->core, cam->node_desc, props);
    if (!cam->stream) {
        LOG("ERROR: pw_stream_new failed for %s", cam->label);
        return -1;
    }
    pw_stream_add_listener(cam->stream, &cam->stream_listener, &stream_events, cam);

    uint8_t podbuf[2048];
    struct spa_pod_builder b = SPA_POD_BUILDER_INIT(podbuf, sizeof(podbuf));
    const struct spa_pod *params[MAX_MODES];
    for (int i = 0; i < cam->nmodes; i++) {
        struct spa_rectangle sz = SPA_RECTANGLE(cam->modes[i].out_w, cam->modes[i].out_h);
        struct spa_fraction fps = SPA_FRACTION(30, 1);
        params[i] = spa_pod_builder_add_object(
            &b, SPA_TYPE_OBJECT_Format, SPA_PARAM_EnumFormat,
            SPA_FORMAT_mediaType,      SPA_POD_Id(SPA_MEDIA_TYPE_video),
            SPA_FORMAT_mediaSubtype,   SPA_POD_Id(SPA_MEDIA_SUBTYPE_raw),
            SPA_FORMAT_VIDEO_format,   SPA_POD_Id(SPA_VIDEO_FORMAT_NV12),
            SPA_FORMAT_VIDEO_size,     SPA_POD_Rectangle(&sz),
            SPA_FORMAT_VIDEO_framerate, SPA_POD_Fraction(&fps));
    }

    int rc = pw_stream_connect(cam->stream,
                               PW_DIRECTION_OUTPUT,
                               PW_ID_ANY,
                               PW_STREAM_FLAG_DRIVER | PW_STREAM_FLAG_MAP_BUFFERS,
                               params, (uint32_t)cam->nmodes);
    if (rc < 0) {
        LOG("ERROR: pw_stream_connect failed for %s: %d", cam->label, rc);
        return -1;
    }
    LOG("Registered PipeWire camera: \"%s\" (%s, %d modes)",
        cam->node_desc, cam->node_name, cam->nmodes);
    return 0;
}

static void on_core_error(void *userdata, uint32_t id, int seq, int res, const char *message) {
    (void)userdata;
    LOG("PipeWire core error id=%u seq=%d res=%d: %s", id, seq, res, message);
    if (id == PW_ID_CORE && res == -EPIPE) g_quit = 1;
}

static const struct pw_core_events core_events = {
    PW_VERSION_CORE_EVENTS,
    .error = on_core_error,
};

static void on_signal(int sig) {
    (void)sig;
    g_quit = 1;
}

int main(int argc, char **argv) {
    struct app_ctx app;
    memset(&app, 0, sizeof(app));
    const char *env_cpf = getenv("SP7_CPF_DIR");
    app.cpf_dir = (env_cpf && env_cpf[0]) ? env_cpf : "win-drv/extracted";

    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--cpf-dir") && i + 1 < argc)
            app.cpf_dir = argv[++i];
    }

    /* Silence stdout spam from Intel libia_log PERF messages while keeping stderr logs */
    int devnull = open("/dev/null", O_WRONLY);
    if (devnull >= 0) {
        dup2(devnull, STDOUT_FILENO);
        close(devnull);
    }

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGPIPE, SIG_IGN);

    if (discover_hardware(&app.hw) < 0) return 1;

    pthread_mutex_init(&app.mgr_mtx, NULL);
    pthread_cond_init(&app.mgr_cond, NULL);

    pw_init(&argc, &argv);
    app.loop = pw_thread_loop_new("sp7-camd", NULL);
    if (!app.loop) { LOG("ERROR: pw_thread_loop_new failed"); return 1; }

    app.context = pw_context_new(pw_thread_loop_get_loop(app.loop), NULL, 0);
    app.core = pw_context_connect(app.context, NULL, 0);
    if (!app.core) { LOG("ERROR: pw_context_connect failed"); return 1; }
    pw_core_add_listener(app.core, &app.core_listener, &core_events, &app);

    app.cams[0] = (struct cam_stream){
        .app = &app, .id = 0, .label = "Front (OV5693)",
        .node_name = "sp7_front_camera",
        .node_desc = "Surface Pro 7 Front Camera",
        .node_nick = "SP7 Front Camera",
        .cpf_path = "OV5693_13P2BA540_ICL.cpf",
        .modes = front_modes, .nmodes = (int)(sizeof(front_modes) / sizeof(front_modes[0])),
        .is_ov8865 = false,
        .v4l2_dev = "/dev/video60", .v4l2_fd = -1,
    };
    app.cams[1] = (struct cam_stream){
        .app = &app, .id = 1, .label = "Rear (OV8865)",
        .node_name = "sp7_rear_camera",
        .node_desc = "Surface Pro 7 Rear Camera",
        .node_nick = "SP7 Rear Camera",
        .cpf_path = "OV8865_XXX_CNL.cpf",
        .modes = rear_modes, .nmodes = (int)(sizeof(rear_modes) / sizeof(rear_modes[0])),
        .is_ov8865 = true,
        .v4l2_dev = "/dev/video61", .v4l2_fd = -1,
    };

    if (app.hw.front_sensor_dev[0]) {
        init_camera_stream(&app, &app.cams[0]);
        init_v4l2_bridge(&app.cams[0]);
    }
    if (app.hw.rear_sensor_dev[0]) {
        init_camera_stream(&app, &app.cams[1]);
        init_v4l2_bridge(&app.cams[1]);
    }

    if (pthread_create(&app.mgr_tid, NULL, hw_manager_thread, &app) != 0) {
        LOG("ERROR: pthread_create failed");
        return 1;
    }
    app.mgr_started = true;

    if (app.cams[0].v4l2_fd >= 0 || app.cams[1].v4l2_fd >= 0) {
        if (pthread_create(&app.v4l2_tid, NULL, v4l2_monitor_thread, &app) == 0)
            app.v4l2_mon_started = true;
    }

    if (pw_thread_loop_start(app.loop) < 0) {
        LOG("ERROR: pw_thread_loop_start failed");
        g_quit = 1;
    } else {
        LOG("sp7-camd ready (on-demand hardware ISP). Waiting for clients...");
        while (!g_quit) usleep(100000);
    }

    LOG("Shutting down sp7-camd...");
    pthread_mutex_lock(&app.mgr_mtx);
    app.cams[0].want_pw = false;
    app.cams[0].want_v4l2 = false;
    app.cams[1].want_pw = false;
    app.cams[1].want_v4l2 = false;
    pthread_cond_broadcast(&app.mgr_cond);
    pthread_mutex_unlock(&app.mgr_mtx);

    if (app.v4l2_mon_started) pthread_join(app.v4l2_tid, NULL);
    if (app.mgr_started) pthread_join(app.mgr_tid, NULL);

    pw_thread_loop_stop(app.loop);
    for (int i = 0; i < 2; i++) {
        if (app.cams[i].v4l2_fd >= 0) close(app.cams[i].v4l2_fd);
        if (app.cams[i].stream) pw_stream_destroy(app.cams[i].stream);
        free(app.cams[i].frame_buf[0]);
        free(app.cams[i].frame_buf[1]);
        pthread_mutex_destroy(&app.cams[i].frame_mtx);
    }
    pw_core_disconnect(app.core);
    pw_context_destroy(app.context);
    pw_thread_loop_destroy(app.loop);
    pw_deinit();
    LOG("Shutdown complete.");
    return 0;
}
