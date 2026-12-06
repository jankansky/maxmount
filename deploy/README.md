# Raspberry Pi deployment (draft)

Target: Raspberry Pi 4B, 64-bit Raspberry Pi OS Lite (Debian 13 "Trixie") with Raspberry Pi's
PREEMPT_RT kernel package. This setup was tested with `6.18.60+rpt-rpi-v8-rt`.

## 0. First boot without a monitor

Raspberry Pi OS (Trixie) configures itself on first boot with cloud-init. After flashing the
card, run the following on the machine that flashed it (tested on macOS):

```sh
deploy/pi/make-cloud-init.sh            # default boot volume: /Volumes/bootfs
```

It asks for a username, password (stored only as a SHA-512 hash), SSH public key, hostname,
timezone and optional Wi-Fi network. It then writes `user-data` and `network-config` to the boot
partition, keeping the originals as `*.orig`. After the first boot, which takes 2-3 minutes,
log in with `ssh USER@HOSTNAME.local`. If setup fails, check `sudo cloud-init status --long`.

## 1. Real-time kernel

Raspberry Pi OS ships a PREEMPT_RT build of its Pi 4 kernel, so no kernel build is needed:

```sh
sudo apt install -y linux-image-rpi-v8-rt     # installs kernel8_rt.img + initramfs8_rt
sudo cp /boot/firmware/config.txt /boot/firmware/config.txt.bak
printf '\n[pi4]\nkernel=kernel8_rt.img\n[all]\n' | sudo tee -a /boot/firmware/config.txt
sudo reboot
uname -v                                      # should contain PREEMPT_RT
```

`auto_initramfs=1` (the default) loads `initramfs8_rt` automatically for that kernel. To go back
to the standard kernel, delete the `kernel=` line, which you can also do from another computer
by editing `config.txt` on the boot partition. Do not use Debian's generic `linux-image-rt-arm64`
kernel; it lacks Raspberry Pi drivers and device-tree setup.

Then reserve core 3 for `mount-rt` by appending to `/boot/firmware/cmdline.txt` (single line):

```
isolcpus=3 nohz_full=3 rcu_nocbs=3 irqaffinity=0-2
```

Use the `performance` CPU frequency governor so frequency changes don't stall the RT core.
Append to the same line in `cmdline.txt`:

```
cpufreq.default_governor=performance
```

Verify with `cyclictest -m -p 90 -a 3 -t 1 -i 1000 -D 1h` while cameras stream, WiFi is busy and
EtherCAT is running. The SOEM backend sends each frame 500 µs before SYNC0, so worst-case wake
latency must stay well below about 400 µs.

Measured on the reference Pi 4 (6.18.60 RT kernel, core 3 isolated, `performance` governor),
running `cyclictest` for 60 s alongside one `stress-ng` load at a time:

| Load on cores 0-2 | Max latency (µs) |
| --- | --- |
| none | 11 |
| `--cpu 3` | 32 |
| `--io 2` | 21 |
| `--memcpy 3` | 17 |
| `--vm 1 --vm-bytes 256M` | 101 |
| `--cpu 3 --io 2 --vm 1` started together | 187 (at stress start) |

Memory bandwidth (`memcpy`) barely affects the isolated core. What does is repeatedly mapping
and unmapping memory (`vm`), because on ARM each change to the page tables broadcasts
TLB invalidations to all cores. Services that run on the Pi should reuse frame buffers instead
of allocating a large array for every camera frame. glibc serves allocations above 128 KiB with
`mmap`/`munmap`.

## 2. Network

| Interface | Role | Configuration |
| --- | --- | --- |
| `eth0` (onboard) | EtherCAT only | No IP; NetworkManager `unmanaged` |
| USB-Ethernet | GigE widefield camera | Static IP on its own subnet, jumbo frames if supported |
| `wlan0` | Laptop / operator | Access point in the field, client mode at a fixed site |

Take the EtherCAT port away from NetworkManager and bring it up at boot without an IP
address. NetworkManager would otherwise keep sending DHCP requests out of it. Once it is
unmanaged, nothing raises the link, and SOEM then reports "no slaves found":

```sh
printf '[keyfile]\nunmanaged-devices=interface-name:eth0\n' | sudo tee /etc/NetworkManager/conf.d/99-ethercat.conf
sudo systemctl reload NetworkManager
sudo cp deploy/pi/ethercat-link@.service /etc/systemd/system/
sudo systemctl enable --now ethercat-link@eth0
ip link show eth0        # want <...,UP,LOWER_UP> once a drive is connected
```

Then put the port's interrupts on `mount-rt`'s isolated core, above its loop's priority (FIFO 90
against mount-rt's 80). Out of the box both of `eth0`'s interrupt threads run on core 0 at FIFO
50, the same as the USB controller, and a GigE camera's 10 MB capture over the USB-Ethernet
adapter delayed EtherCAT replies past their cycle. On the reference Pi five full-frame widefield
captures lost 13 frames; with this, none (and none in 20 s idle, against 4 before):

```sh
sudo install -m 755 deploy/pi/ethercat-irq.sh /usr/local/sbin/ethercat-irq
sudo cp deploy/pi/ethercat-irq@.service /etc/systemd/system/
sudo systemctl enable --now ethercat-irq@eth0
ps -eLo psr,cls,rtprio,comm | grep eth0  # want 3 FF 90 for each irq/NN-eth0 thread
```

The USB controller's interrupt (PCIe MSI) cannot be moved off core 0-2, and need not be.

To inspect the drives on the bus, build SOEM's `slaveinfo` tool with
`cmake -S . -B build -DSOEM_BUILD_SAMPLES=ON && cmake --build build --target slaveinfo`, then
run `sudo build/_deps/soem-build/samples/slaveinfo/slaveinfo eth0 -map`.

Raise socket buffers for GigE Vision: `net.core.rmem_max = 33554432`.

## 3. Time and position (GNSS)

### Now: USB u-blox M8, no PPS

```sh
sudo apt install -y gpsd gpsd-clients chrony          # chrony replaces systemd-timesyncd
# /etc/default/gpsd:
#   DEVICES="/dev/serial/by-id/usb-u-blox_AG_-_www.u-blox.com_u-blox_GNSS_receiver-if00"
#   GPSD_OPTIONS="-n"        # read the receiver even with no clients, so chrony gets time
#   USBAUTO="false"
sudo systemctl enable --now gpsd
sudo install -m 644 deploy/pi/chrony-gps-usb.conf /etc/chrony/conf.d/maxmount-gps.conf
sudo systemctl restart chrony
gpspipe -w -n 10 | grep TPV      # "mode":3 = 3D fix; the antenna needs sky
chronyc sources                   # GPS appears as a refclock next to the network pool
```

Network time (about 1 ms) is preferred while online; the GPS takes over offline. `mount-svc`
reads the telescope position from gpsd (`site: {source: gpsd}`), averaging several 3D fixes and
using the height above the WGS84 ellipsoid. It caches the result in `~/.cache/maxmount`, so the
last position is used when there is no fix.

**GPS time offset.** Over USB, gpsd labels each second when the message arrives, so GPS time
lags by a roughly fixed amount. To measure it:

1. Add `noselect` to the `refclock` line and restart chrony, so the GPS cannot pull the clock
   toward itself while it is being measured.
2. With a fix, wait about 10 minutes for the network servers to settle (`chronyc sources` shows
   `*` on a server).
3. Read the GPS row's `Offset` in `chronyc sourcestats`. A positive value means the GPS reads
   late. Add it to the line's `offset`, remove `noselect`, and restart chrony. The GPS row should
   then read near zero.

On the reference Pi (u-blox M8, firmware SPG 3.01, over USB) the lag measured 36.6 ms with
0.24 ms scatter, so its line reads `offset 0.037`. The calibration is only as good as the network
time it is measured against, a few ms over Wi-Fi. USB time stays at the millisecond level, so satellite passes still need
`--allow-clock-error` until a PPS receiver is wired (below).

### Later: GNSS with PPS on a GPIO

- Wire the GNSS module's PPS output to GPIO 18 (3.3 V logic) and add
  `dtoverlay=pps-gpio,gpiopin=18` to `/boot/firmware/config.txt`.
- Check pulses with `ppstest /dev/pps0`.
- Run `gpsd` on the receiver's serial/USB port and use [`pi/chrony.conf`](pi/chrony.conf).
- The existing USB u-blox M8 (`1546:01a8`) provides position and a coarse time reference only.

## 4. Build on the Pi

```sh
sudo apt install -y build-essential cmake ninja-build git libyaml-cpp-dev libgtest-dev \
                    protobuf-compiler libprotobuf-dev
git clone https://github.com/jankansky/maxmount.git && cd maxmount
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo \
      -DMAXMOUNT_WITH_SOEM=ON -DMAXMOUNT_WITH_ZENOH=ON -DMAXMOUNT_SETCAP=ON
cmake --build build && ctest --test-dir build
```

zenoh-c 1.10.2 is downloaded as a prebuilt aarch64 archive and linked statically. If you
prefer Eclipse's Debian packages (`libzenohc-dev` from download.eclipse.org/zenoh/debian-repo),
CMake uses them instead.

Python services (`mount-svc`):

```sh
sudo apt install -y python3-venv
python3 -m venv svc/.venv && svc/.venv/bin/pip install -e 'svc[dev]'
svc/.venv/bin/python -m pytest svc/tests
```

## 5. Services

systemd units for `mount-rt`, `mount-svc` and the Zenoh router will be added as they are written.
