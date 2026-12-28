# Surface Pro 7 Camera — Intel IPU4P Hardware ISP (`sp7-psys-hal`)

**Hardware-accelerated Intel IPU4P PSYS ISP userspace HAL, continuous rear autofocus, and on-demand PipeWire / V4L2 camera daemon for the Microsoft Surface Pro 7 on Linux.**

Replaces CPU-bound `libcamera` SoftISP with the Surface Pro 7's native **Intel IPU4P (Ice Lake, PCI `8086:8a19`) hardware ISP (`/dev/ipu-psys0`, Program Group 156)** and closed-loop hardware 3A (AE / AWB / PA / SA / GBCE), exposing both cameras natively to desktop apps (browsers, Meet/Zoom, OBS, Snapshot) via PipeWire.

## Highlights

- **Hardware ISP pipeline (PG 156):** Hardware BLC, linearization, LSC (lens shading), DPC, BNLM + XNR4 denoising, demosaic, CCM + ACM color correction, VCR2, GBCE tone mapping, IEFD sharpening, and hardware 3A statistics (`80×60` RGBS AWB grid, AE histogram, AF grid) running on the IPU4P DSPs in **~5–6 ms/frame**.
- **Rear continuous autofocus (`dw9719` VCM):** Closed-loop hardware AF combining PG 156 AF statistics (`ia_isp_bxt_statistics_convert_af_from_binary`), `ia_aiq_af_run`, and the `dw9719` voice-coil motor (`V4L2_CID_FOCUS_ABSOLUTE`). The VCM subdev is opened only while the rear camera streams (zero idle power).
- **On-demand PipeWire daemon (`sp7-camd`):** Exposes **Surface Pro 7 Front Camera** (`ov5693`) and **Surface Pro 7 Rear Camera** (`ov8865`) as native PipeWire `Video/Source` (`Camera`) nodes. Sensors, ISYS, VCM, and PSYS are opened *only* while an application is actively streaming; when idle, all FDs close immediately and PCI `00:05.0` runtime-suspends to `D3hot`.
- **Optional on-demand legacy V4L2 bridge (`v4l2loopback`):** When `v4l2loopback` is installed (`video_nr=60,61`), `sp7-camd` exposes `/dev/video60` (Front `1280×960` YUYV) and `/dev/video61` (Rear `1600×1200` YUYV) for legacy V4L2-only apps (`ffmpeg`, OBS V4L2, Zoom, OpenCV), waking hardware strictly on demand via `V4L2_EVENT_PRI_CLIENT_USAGE` and staying hidden from PipeWire/WirePlumber to avoid duplicate camera entries.
- **Linux 7.3 kernel fixes:** Includes a minimal 4-file patch (`patches/ipu4p-linux-7.3-psys-fixes.patch`) fixing non-snooping PSYS/ISYS cache coherency under Linux 7.3 (`dev_dma_skip_sync`), `PS_FREQ_CTL` clock override (`BIT(7)`), `ipu4-resources` zero-size resource handling, and `dma_buf_vmap_unlocked`.

## Verified Performance (Surface Pro 7, Linux 7.3.10-surface)

| Camera & Mode | Sustained FPS | Active Time / Frame | HW PSYS Time | CPU Usage |
|---|---:|---:|---:|---:|
| **Front (`ov5693`) `1280×960` NV12** | **29.00 fps** | 8.58 ms (116 fps ceiling) | 4.90 ms | 11.2% of 1 core (~1.4% total) |
| **Front (`ov5693`) `1920×1080` NV12** | **29.01 fps** | 11.70 ms (85 fps ceiling) | 6.26 ms | 16.7% of 1 core (~2.1% total) |
| **Rear (`ov8865`) `1600×1200` NV12** | **30.40 fps** | 11.28 ms (89 fps ceiling) | 6.27 ms | 15.0% of 1 core (~1.9% total) |

Supported PipeWire modes (`NV12`, 30 fps):
- **Surface Pro 7 Front Camera (`sp7_front_camera`):** `1280×960` (default, 4:3 full FOV), `1280×720`, `1920×1080`
- **Surface Pro 7 Rear Camera (`sp7_rear_camera`):** `1600×1200` (default, 4:3 full FOV), `1280×720`

## Architecture

```
OV5693 / OV8865 (MIPI CSI-2) + DW9719 VCM (Rear AF)
  └─▶ intel-ipu4p-isys (/dev/media0, /dev/video42, BG10)
        └─▶ sp7-camd: crop (odd y: BGGR → GRBG) + pack 51px/64B RAW10
              └─▶ /dev/ipu-psys0 (PG 156 hardware ISP, ~5–6 ms)
                    ├─▶ 12-bit planar YUV420 ──▶ 8-bit NV12 ──▶ PipeWire Video/Source
                    │                         └─▶ (optional) YUYV ──▶ /dev/video60–61 (v4l2loopback)
                    └─▶ 3A stats (RGBS/AE/AF) ──▶ ia_isp_bxt + ia_aiq ──▶ exposure/gain, DW9719 AF, next-frame PAL
```

## Prerequisites

- **Hardware:** Microsoft Surface Pro 7 (Intel Ice Lake, PCI `00:05.0`, `8086:8a19` rev 03)
- **Firmware:** `/lib/firmware/intel/ipu/ipu4p_fw.bin` (from your Surface Pro 7 Windows driver package or `sp7-camera-dkms` install)
- **Sensor tuning files (`.cpf`, proprietary — not bundled):**
  Extract from your official Microsoft Surface Pro 7 Windows driver MSI (or Windows partition under `C:\Windows\System32\DriverStore\FileRepository\`) and place in `win-drv/extracted/`:
  - `OV5693_13P2BA540_ICL.cpf`
  - `OV8865_XXX_CNL.cpf`
- **Build tools & libraries:** `gcc`, `make`, `patch`, `git`, `dkms`, `pkg-config`, kernel headers (`/lib/modules/$(uname -r)/build`), `libpipewire-0.3` dev headers, `wireplumber`.
- **Optional (legacy V4L2-only apps):** `v4l2loopback-dkms` (`>= 0.13`, for `V4L2_EVENT_PRI_CLIENT_USAGE` on-demand wakeups on `/dev/video60` and `/dev/video61`).

## Build & Install

1. **Fetch upstream repos (`sp7-ipu4-camera` + `ipu4p-3alib`), patch & build kernel modules + `sp7-camd`:**
   ```bash
   ./scripts/setup_deps.sh
   ```

2. **Place your Surface Pro 7 `.cpf` tuning files:**
   ```bash
   mkdir -p win-drv/extracted
   cp /path/to/OV5693_13P2BA540_ICL.cpf /path/to/OV8865_XXX_CNL.cpf win-drv/extracted/
   ```

3. **Install the patched kernel modules via DKMS, plus udev rules and boot config:**
   ```bash
   sudo ./scripts/install_sp7_psys_hal.sh
   ```
   *(Registers and installs `sp7-psys-hal/0.1.0` via DKMS so all 5 `intel-ipu4p*` modules automatically rebuild on kernel updates, coexisting cleanly with stock `sp7-ipu4p` sensor drivers.)*

4. **Configure WirePlumber & enable the user service:**
   ```bash
   mkdir -p ~/.config/wireplumber/wireplumber.conf.d ~/.config/systemd/user
   cp configs/wireplumber/*.conf ~/.config/wireplumber/wireplumber.conf.d/
   cp configs/systemd/sp7-camd.service ~/.config/systemd/user/
   # Update paths inside ~/.config/systemd/user/sp7-camd.service if cloned outside ~/Work/sp7-psys-hal
   systemctl --user daemon-reload
   systemctl --user restart wireplumber.service
   systemctl --user enable --now sp7-camd.service
   ```

5. **Enable PipeWire cameras in Chromium (if using Chromium/Brave/Electron):**
   Add `WebRtcPipeWireCamera` to `--enable-features=...` in `~/.config/chromium-flags.conf` (or enable `chrome://flags/#enable-webrtc-pipewire-camera`) and restart Chromium.

6. **Reboot** (if `intel_ipu6` was previously bound to PCI `00:05.0`), then verify:
   ```bash
   wpctl status   # Should list Surface Pro 7 Front Camera and Surface Pro 7 Rear Camera
   ```

## Standalone CLI Testing

To benchmark or capture frames directly without PipeWire (after configuring `/dev/media0`):
```bash
./tools/sp7_live_psys --frames 60 --nv12 /tmp/front.nv12
./tools/sp7_live_psys --rear --frames 60 --nv12 /tmp/rear.nv12
```

## OV7251 IR Camera Status (Experimental / Not Enabled)

The Surface Pro 7's Windows Hello IR sensor (`ov7251 2-0060`, `640×480` `Y10_1X10`, single-lane `Intel IPU4 CSI-2 1` / source 6) enumerates on `/dev/media0`, but live capture on `intel-ipu4p-isys` currently reproduces upstream's documented CSI-2 source-6 D-PHY failure (`receiver_errors=0x643`, `Incomplete long packet` + `DPHY non-recoverable synchronization error` across 31 sensor retries, `0` bytes captured, followed by an ISYS stream-stop timeout). In addition, IR illuminator strobing requires an out-of-tree `ov7251` module patch. To preserve Front and Rear RGB camera reliability, OV7251 IR capture is intentionally not enabled in `sp7-camd`.

## Rollback

To cleanly remove the installed modules/configs and revert to stock `intel_ipu6` + `libcamera` SoftISP:
```bash
sudo ./scripts/restore_stock_ipu6.sh
```

## Key Technical Findings Documented in This Repo

- **Linux 7.3 non-snooping DMA:** With `CONFIG_DMA_NEED_SYNC=y` and `dev_dma_skip_sync`, `dma_sync_sg_for_{device,cpu}` is skipped on x86_64 while IPU4P `MMU1`/`MMU1R` is non-snooping. Explicit `clflush_cache_range()` in `ipu4-psys.c` and `ipu-isys-queue.c` restores coherency.
- **PG 156 wire formats:** `DATA_IN` (`GRBG10`) uses native **51 pixels per 64-byte word** (`510` data bits + `2` padding bits, LE); `DATA_OUT` (`YUV420`) outputs **12-bit unsigned planar YUV420 (`yuv420p12le`, neutral chroma `2048`)**.
- **Zero-sized spatial terminals:** Any spatial terminal with `ipu_pg_die_get_terminal_payload_size() == 0` must have its kernel bit cleared from `kernel_bitmap` (`0x1d1f43fbfffdffde` for PG 156) or SPC halts at `pc=0x8`.
- **Color/highlight accuracy:** `pa_res->black_level` (~64) is in 12-bit units (= 16 in 10-bit, matching Linux `ov5693`/`ov8865` directly), and `ia_isp_bxt` must be called with `media_format_legacy` (`0x00`) and `stream_id = 60000` to avoid 12-bit CSC chroma wraparound on bright highlights.

## Credits

- Upstream IPU4P kernel driver base: [georgemihaila/sp7-ipu4-camera](https://github.com/georgemihaila/sp7-ipu4-camera)
- IPU4P 3A/PAL/CSS userspace libraries: [RajmohanMani/ipu4p-3alib](https://github.com/RajmohanMani/ipu4p-3alib)
- Surface Pro 7 sensor/VCM options reference: [RWS-HeNa93/sp7-camera-dkms](https://github.com/RWS-HeNa93/sp7-camera-dkms)
