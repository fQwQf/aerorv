#!/usr/bin/env python3
"""
AeroVM One-Click XFCE4 Graphical Desktop Image Builder (Alpine Linux 3.21, RISC-V 64)

Features:
  - Python 3.8..3.14+ compatible (handles PEP 706 tarfile `filter="fully_trusted"`).
  - External NTFS/exFAT drive safe (stages symlinks & rootfs in `/tmp` tmpfs/ext4
    and formats `desktop.ext4` with `-E root_owner=0:0`).
  - Zero `cpio` CLI dependency (built-in pure-Python SVR4 `newc` CPIO packer).
  - Fault-tolerant first-boot XFCE4 installer (`start_xfce.sh`): preserves real
    `apk` exit codes (no `| tee` status masking), auto-falls back across official
    and fast mirrors, and drops cleanly to a shell if the host is offline.
"""
import argparse
import gzip
import inspect
import os
import shutil
import stat
import subprocess
import sys
import tarfile
import tempfile
import urllib.request
from pathlib import Path

DEFAULT_MIRRORS = [
    "http://mirrors.tuna.tsinghua.edu.cn/alpine",
    "http://mirrors.ustc.edu.cn/alpine",
    "http://dl-cdn.alpinelinux.org/alpine",
]

ALPINE_VER = "v3.21"
MINIROOTFS_REL = f"{ALPINE_VER}/releases/riscv64/alpine-minirootfs-3.21.3-riscv64.tar.gz"


def fetch_url(url: str, dest: Path) -> None:
    req = urllib.request.Request(
        url,
        headers={"User-Agent": "AeroVM-Desktop-Builder/1.0"},
    )
    with urllib.request.urlopen(req, timeout=45) as resp, open(dest, "wb") as out:
        shutil.copyfileobj(resp, out)


def fetch_with_fallback(mirrors: list[str], rel_path: str, dest: Path) -> str:
    if dest.exists() and dest.stat().st_size > 0:
        print(f"[Cache] Reusing {dest.name} ({dest.stat().st_size / 1048576:.2f} MiB)")
        return mirrors[0]
    last_err = None
    for m in mirrors:
        url = f"{m.rstrip('/')}/{rel_path.lstrip('/')}"
        print(f"[Fetch] {url}")
        tmp_dest = dest.with_suffix(dest.suffix + ".part")
        try:
            fetch_url(url, tmp_dest)
            tmp_dest.replace(dest)
            return m
        except Exception as exc:
            last_err = exc
            if tmp_dest.exists():
                tmp_dest.unlink()
            print(f"  [Warn] Mirror failed ({exc}), trying next mirror...")
    raise RuntimeError(f"Failed to download {rel_path}: {last_err}")


def safe_extract_tar(tf: tarfile.TarFile, dest: Path) -> None:
    sig = inspect.signature(tf.extractall)
    if "filter" in sig.parameters:
        tf.extractall(dest, filter="fully_trusted")
    else:
        tf.extractall(dest)


def parse_apkindex_pkg(index_tar_gz: Path, pkg_name: str) -> tuple[str, str]:
    """Return (version, filename) for `pkg_name` from APKINDEX.tar.gz."""
    with tarfile.open(index_tar_gz, "r:gz") as tf:
        f = tf.extractfile("APKINDEX")
        assert f is not None
        raw = f.read().decode("utf-8", "replace")
    for block in raw.split("\n\n"):
        fields = {}
        for line in block.splitlines():
            if len(line) >= 2 and line[1] == ":":
                fields[line[0]] = line[2:]
        if fields.get("P") == pkg_name:
            ver = fields["V"]
            return ver, f"{pkg_name}-{ver}.apk"
    raise KeyError(f"Package {pkg_name!r} not found in {index_tar_gz}")


def pack_cpio_newc(root_dir: Path, out_file: Path) -> None:
    """Pure-Python SVR4 `newc` (`070701`) CPIO packer (forces root 0:0 ownership)."""
    ino = 1
    with open(out_file, "wb") as out:
        def write_entry(name: str, mode: int, data: bytes, nlink: int = 1) -> None:
            nonlocal ino
            nb = name.encode("utf-8") + b"\x00"
            hdr = (
                "070701"
                f"{ino:08X}{mode:08X}{0:08X}{0:08X}{nlink:08X}{0:08X}"
                f"{len(data):08X}{0:08X}{0:08X}{0:08X}{0:08X}"
                f"{len(nb):08X}{0:08X}"
            ).encode("ascii")
            ino += 1
            out.write(hdr + nb)
            pad = (-(len(hdr) + len(nb))) & 3
            if pad:
                out.write(b"\x00" * pad)
            if data:
                out.write(data)
                dpad = (-len(data)) & 3
                if dpad:
                    out.write(b"\x00" * dpad)

        write_entry(".", 0o040755, b"", nlink=2)
        for dirpath, dirnames, filenames in os.walk(root_dir):
            dirnames.sort()
            filenames.sort()
            rel_dir = os.path.relpath(dirpath, root_dir)
            for d in dirnames:
                p = os.path.join(dirpath, d)
                rel = d if rel_dir == "." else f"{rel_dir}/{d}"
                st = os.lstat(p)
                if stat.S_ISLNK(st.st_mode):
                    write_entry(rel, 0o120777, os.readlink(p).encode("utf-8"))
                else:
                    write_entry(rel, 0o040000 | (st.st_mode & 0o7777), b"", nlink=2)
            for fn in filenames:
                p = os.path.join(dirpath, fn)
                rel = fn if rel_dir == "." else f"{rel_dir}/{fn}"
                st = os.lstat(p)
                if stat.S_ISLNK(st.st_mode):
                    write_entry(rel, 0o120777, os.readlink(p).encode("utf-8"))
                elif stat.S_ISREG(st.st_mode):
                    with open(p, "rb") as fp:
                        data = fp.read()
                    write_entry(rel, 0o100000 | (st.st_mode & 0o7777), data)

        nb = b"TRAILER!!!\x00"
        hdr = ("070701" + "00000000" * 11 + f"{len(nb):08X}" + "00000000").encode("ascii")
        out.write(hdr + nb)
        pad = (-(len(hdr) + len(nb))) & 3
        if pad:
            out.write(b"\x00" * pad)
        rem = out.tell() % 512
        if rem:
            out.write(b"\x00" * (512 - rem))


def main() -> None:
    ap = argparse.ArgumentParser(description="Build AeroVM XFCE4 Desktop Linux image (Alpine v3.21 riscv64)")
    ap.add_argument("-o", "--out-dir", default="gui_vm", help="Output directory (default: gui_vm)")
    ap.add_argument("--size", default="4G", help="Ext4 root disk size passed to truncate (default: 4G)")
    ap.add_argument("--mirror", default=None, help="Preferred Alpine mirror URL (e.g. http://mirrors.tuna.tsinghua.edu.cn/alpine)")
    ap.add_argument(
        "--update-initrd",
        action="store_true",
        help="Only rebuild initramfs.cpio (preserves existing desktop.ext4 & installed XFCE4 packages and auto-upgrades PID 1 poweroff/reboot hooks on next boot)",
    )
    args = ap.parse_args()

    if not args.update_initrd and shutil.which("mkfs.ext4") is None:
        sys.exit("Error: `mkfs.ext4` (e2fsprogs) is required on the host to create desktop.ext4.")

    mirrors = ([args.mirror.rstrip("/")] if args.mirror else []) + DEFAULT_MIRRORS
    out_dir = Path(args.out_dir).resolve()
    cache_dir = out_dir / "cache"
    cache_dir.mkdir(parents=True, exist_ok=True)

    # 1. Download minirootfs + APKINDEX + linux-lts kernel/modules
    rootfs_tgz = cache_dir / Path(MINIROOTFS_REL).name
    active_mirror = fetch_with_fallback(mirrors, MINIROOTFS_REL, rootfs_tgz)

    idx_tgz = cache_dir / "APKINDEX-main.tar.gz"
    fetch_with_fallback([active_mirror] + mirrors, f"{ALPINE_VER}/main/riscv64/APKINDEX.tar.gz", idx_tgz)
    _, kernel_apk_name = parse_apkindex_pkg(idx_tgz, "linux-lts")
    kernel_apk = cache_dir / kernel_apk_name
    fetch_with_fallback([active_mirror] + mirrors, f"{ALPINE_VER}/main/riscv64/{kernel_apk_name}", kernel_apk)

    # 2. Stage everything inside /tmp so NTFS/exFAT external drives never break symlinks
    with tempfile.TemporaryDirectory(prefix="aerovm_gui_stage_") as work_str:
        work = Path(work_str)
        kdir = work / "kernel"
        initdir = work / "initdir"
        rootdir = work / "rootdir"
        for d in (kdir, initdir, rootdir):
            d.mkdir(parents=True, exist_ok=True)

        print("[1/4] Extracting Linux 6.12 LTS kernel & VirtIO/DRM/FUSE modules...")
        with tarfile.open(kernel_apk, "r:gz") as tf:
            safe_extract_tar(tf, kdir)

        vmlinuz_path = kdir / "boot/vmlinuz-lts"
        image_out = out_dir / "Image"
        with open(vmlinuz_path, "rb") as f:
            magic = f.read(2)
        if magic == b"\x1f\x8b":
            with gzip.open(vmlinuz_path, "rb") as fin, open(image_out, "wb") as fout:
                shutil.copyfileobj(fin, fout)
        else:
            shutil.copyfile(vmlinuz_path, image_out)

        # Copy full /lib/modules into rootdir so all drivers (virtio, input, sound, fuse, net) load cleanly
        with tarfile.open(rootfs_tgz, "r:gz") as tf:
            safe_extract_tar(tf, rootdir)
        with tarfile.open(rootfs_tgz, "r:gz") as tf:
            safe_extract_tar(tf, initdir)

        src_mods = kdir / "lib/modules"
        if src_mods.exists():
            dst_mods = rootdir / "lib/modules"
            if dst_mods.exists():
                shutil.rmtree(dst_mods)
            shutil.copytree(src_mods, dst_mods, symlinks=True)

        # Decompress essential boot modules into initramfs /modules
        boot_mod_names = [
            "virtio_ring.ko.gz", "virtio.ko.gz", "virtio_mmio.ko.gz",
            "virtio_pci_modern_dev.ko.gz", "virtio_pci_legacy_dev.ko.gz", "virtio_pci.ko.gz",
            "virtio_blk.ko.gz", "virtio_input.ko.gz",
            "failover.ko.gz", "net_failover.ko.gz", "virtio_net.ko.gz",
            "fuse.ko.gz", "virtiofs.ko.gz",
        ]
        mod_map: dict[str, Path] = {}
        for p in src_mods.rglob("*.ko*"):
            mod_map[p.name] = p

        init_mods = initdir / "modules"
        init_mods.mkdir(exist_ok=True)
        for mname in boot_mod_names:
            if mname in mod_map:
                ko_plain = mname[:-3] if mname.endswith(".gz") else mname
                with gzip.open(mod_map[mname], "rb") as fin, open(init_mods / ko_plain, "wb") as fout:
                    shutil.copyfileobj(fin, fout)

        def install_lifecycle_hooks(base_dir: Path) -> None:
            """Install BusyBox /sbin/init PID-1 inittab, clean shutdown/reboot scripts, and XFCE launchers."""
            (base_dir / "etc").mkdir(parents=True, exist_ok=True)
            (base_dir / "sbin").mkdir(parents=True, exist_ok=True)
            (base_dir / "usr/local/sbin").mkdir(parents=True, exist_ok=True)
            (base_dir / "usr/share/applications").mkdir(parents=True, exist_ok=True)
            (base_dir / "root/Desktop").mkdir(parents=True, exist_ok=True)

            (base_dir / "etc/inittab").write_text(
                "::sysinit:/sbin/aerovm_boot\n"
                "ttyS0::respawn:/bin/sh -l\n"
                "::ctrlaltdel:/sbin/reboot\n"
                "::shutdown:/sbin/aerovm_shutdown\n"
            )

            aerovm_boot = base_dir / "sbin/aerovm_boot"
            aerovm_boot.write_text("""#!/bin/sh
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
export HOME=/root

mount -t proc proc /proc 2>/dev/null || true
mount -t sysfs sysfs /sys 2>/dev/null || true
mount -t devtmpfs devtmpfs /dev 2>/dev/null || mdev -s
mkdir -p /dev/pts /dev/shm /run /tmp /var/log /mnt/host
mount -t devpts devpts /dev/pts 2>/dev/null || true
mount -t tmpfs tmpfs /dev/shm 2>/dev/null || true
mount -t tmpfs tmpfs /run 2>/dev/null || true
mount -t tmpfs tmpfs /tmp 2>/dev/null || true

hostname -F /etc/hostname 2>/dev/null || true
ip link set lo up 2>/dev/null || true
if ip link show eth0 >/dev/null 2>&1; then
    ip link set eth0 up
    ip addr add 10.0.2.15/24 dev eth0 2>/dev/null || true
    ip route add default via 10.0.2.2 dev eth0 2>/dev/null || true
fi

mount -t virtiofs host /mnt/host 2>/dev/null || true

echo "=================================================================="
echo " AeroVM Desktop Console Ready (Host folder -> /mnt/host)"
echo " Power/Reboot: 'poweroff' / 'reboot' | CLI Ctrl-A r / Ctrl-A x"
echo " GUI Exit: Desktop Power icons, SDL [X], or Ctrl+Alt+Q"
echo "=================================================================="

if [ -x /root/start_xfce.sh ]; then
    /root/start_xfce.sh &
fi
""")
            aerovm_boot.chmod(0o755)

            aerovm_shutdown = base_dir / "sbin/aerovm_shutdown"
            aerovm_shutdown.write_text("""#!/bin/sh
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
echo "[AeroVM] Syncing filesystems for clean system transition..." > /dev/console 2>/dev/null || true
killall Xorg xfce4-session dbus-daemon udevd 2>/dev/null || true
usleep 150000 2>/dev/null || true
sync
umount /mnt/host 2>/dev/null || true
mount -o remount,ro / 2>/dev/null || true
sync
""")
            aerovm_shutdown.chmod(0o755)

            # Backward-compatible entrypoint in case an older cmdline/initramfs invokes /sbin/aerovm_init
            aerovm_init = base_dir / "sbin/aerovm_init"
            aerovm_init.write_text("""#!/bin/sh
exec /sbin/init "$@"
""")
            aerovm_init.chmod(0o755)

            # SysV / XFCE xfsm-shutdown-helper compatible `shutdown` command
            shutdown_cmd = base_dir / "usr/local/sbin/shutdown"
            shutdown_cmd.write_text("""#!/bin/sh
ACTION="poweroff"
for arg in "$@"; do
    case "$arg" in
        -r|--reboot) ACTION="reboot" ;;
        -h|-P|-H|--halt|--poweroff) ACTION="poweroff" ;;
    esac
done
if [ "$ACTION" = "reboot" ]; then
    exec /sbin/reboot
else
    exec /sbin/poweroff
fi
""")
            shutdown_cmd.chmod(0o755)

            poff_desktop = (
                "[Desktop Entry]\n"
                "Version=1.0\n"
                "Type=Application\n"
                "Name=Power Off AeroVM\n"
                "Name[zh_CN]=关闭虚拟机 (Power Off)\n"
                "Comment=Cleanly sync filesystems and power off AeroVM\n"
                "Exec=/sbin/poweroff\n"
                "Icon=system-shutdown\n"
                "Terminal=false\n"
                "Categories=System;\n"
            )
            reb_desktop = (
                "[Desktop Entry]\n"
                "Version=1.0\n"
                "Type=Application\n"
                "Name=Reboot AeroVM\n"
                "Name[zh_CN]=重启虚拟机 (Reboot)\n"
                "Comment=Cleanly sync filesystems and reboot AeroVM\n"
                "Exec=/sbin/reboot\n"
                "Icon=system-reboot\n"
                "Terminal=false\n"
                "Categories=System;\n"
            )
            for dst in (
                base_dir / "usr/share/applications/aerovm-poweroff.desktop",
                base_dir / "root/Desktop/aerovm-poweroff.desktop",
            ):
                dst.write_text(poff_desktop)
                dst.chmod(0o755)
            for dst in (
                base_dir / "usr/share/applications/aerovm-reboot.desktop",
                base_dir / "root/Desktop/aerovm-reboot.desktop",
            ):
                dst.write_text(reb_desktop)
                dst.chmod(0o755)
            (base_dir / ".aerovm_lifecycle_v2").write_text("2\n")

        print("[2/4] Building initramfs.cpio (with automatic PID-1 poweroff/reboot migration)...")
        for sub in ("proc", "sys", "dev", "newroot"):
            (initdir / sub).mkdir(exist_ok=True)
        install_lifecycle_hooks(initdir / "aerovm_overlay")

        init_sh = """#!/bin/sh
busybox mount -t proc proc /proc
busybox mount -t sysfs sysfs /sys
busybox mount -t devtmpfs devtmpfs /dev 2>/dev/null || busybox mdev -s

for m in virtio_ring virtio virtio_mmio virtio_pci_modern_dev virtio_pci_legacy_dev virtio_pci \
         virtio_blk virtio_input failover net_failover virtio_net fuse virtiofs; do
    [ -f "/modules/$m.ko" ] && busybox insmod "/modules/$m.ko" 2>/dev/null || true
done
busybox mdev -s

for i in $(busybox seq 1 30); do
    [ -b /dev/vda ] && break
    busybox usleep 50000
    busybox mdev -s
done

busybox mount -t ext4 -o rw,noatime /dev/vda /newroot
busybox mkdir -p /newroot/dev /newroot/proc /newroot/sys /newroot/mnt/host
if [ ! -f /newroot/.aerovm_lifecycle_v2 ] && [ -d /aerovm_overlay ]; then
    busybox cp -af /aerovm_overlay/. /newroot/
    busybox sync
fi
busybox mount --move /dev /newroot/dev 2>/dev/null || true
exec busybox switch_root /newroot /sbin/init
"""
        init_path = initdir / "init"
        init_path.write_text(init_sh)
        init_path.chmod(0o755)
        pack_cpio_newc(initdir, out_dir / "initramfs.cpio")

        if args.update_initrd:
            print(f"[Done] Updated {out_dir / 'initramfs.cpio'} (existing desktop.ext4 preserved intact!).")
            return

        print("[3/4] Configuring XFCE4 Desktop auto-installer & Xorg fbdev session...")
        (rootdir / "etc/hostname").write_text("aerovm-desktop\n")
        (rootdir / "etc/hosts").write_text(
            "127.0.0.1\tlocalhost aerovm-desktop\n"
            "::1\t\tlocalhost aerovm-desktop\n"
        )
        (rootdir / "etc/resolv.conf").write_text("nameserver 10.0.2.2\nnameserver 223.5.5.5\nnameserver 1.1.1.1\n")

        # Mask xfce4-power-manager autostart (suppresses ConsoleKit/backlight noise in a VM)
        autostart_dir = rootdir / "root/.config/autostart"
        autostart_dir.mkdir(parents=True, exist_ok=True)
        (autostart_dir / "xfce4-power-manager.desktop").write_text(
            "[Desktop Entry]\nType=Application\nName=Power Manager\nHidden=true\n"
        )

        # Disable xfwm4 software drop-shadow compositing for instant tear-free window dragging on fbdev
        xfwm4_dir = rootdir / "root/.config/xfce4/xfconf/xfce-perchannel-xml"
        xfwm4_dir.mkdir(parents=True, exist_ok=True)
        (xfwm4_dir / "xfwm4.xml").write_text(
            '<?xml version="1.0" encoding="UTF-8"?>\n'
            '<channel name="xfwm4" version="1.0">\n'
            '  <property name="general" type="empty">\n'
            '    <property name="use_compositing" type="bool" value="false"/>\n'
            '  </property>\n'
            '</channel>\n'
        )

        mirror_list_sh = " ".join(f'"{m}"' for m in dict.fromkeys([active_mirror] + DEFAULT_MIRRORS))

        xorg_conf_dir = rootdir / "etc/X11/xorg.conf.d"
        xorg_conf_dir.mkdir(parents=True, exist_ok=True)
        (xorg_conf_dir / "10-fbdev.conf").write_text("""Section "Device"
    Identifier "AeroVM Linear Framebuffer"
    Driver     "fbdev"
    Option     "fbdev" "/dev/fb0"
    Option     "ShadowFB" "true"
EndSection

Section "ServerFlags"
    Option "AutoAddDevices" "true"
    Option "BlankTime"      "0"
    Option "StandbyTime"    "0"
    Option "SuspendTime"    "0"
    Option "OffTime"        "0"
EndSection
""")

        xinitrc = rootdir / "root/.xinitrc"
        xinitrc.parent.mkdir(parents=True, exist_ok=True)
        xinitrc.write_text("""#!/bin/sh
export LANG=zh_CN.UTF-8
export LC_ALL=zh_CN.UTF-8
export XDG_RUNTIME_DIR=/tmp/xdg-runtime-root
mkdir -p "$XDG_RUNTIME_DIR" && chmod 700 "$XDG_RUNTIME_DIR"
xsetroot -solid "#1e293b" 2>/dev/null || true
exec dbus-launch --exit-with-session startxfce4
""")
        xinitrc.chmod(0o755)

        start_xfce = rootdir / "root/start_xfce.sh"
        start_xfce.write_text(f"""#!/bin/sh
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
export HOME=/root

PKGS="xorg-server xf86-video-fbdev xf86-input-libinput xinit xsetroot \
eudev dbus dbus-x11 elogind polkit-elogind xfce4 xfce4-terminal xfce4-taskmanager xfce4-screenshooter \
thunar mousepad ristretto adwaita-icon-theme adwaita-xfce-icon-theme \
font-dejavu font-noto-cjk font-noto-emoji dillo bash curl git htop nano vim fastfetch"

if [ ! -f /.xfce_installed ] || [ ! -x /usr/bin/startxfce4 ]; then
    echo "[AeroVM] First boot: installing XFCE4 Desktop, Chinese fonts, browser & tools ..."
    INSTALLED=0
    for MIRROR in {mirror_list_sh}; do
        echo "[AeroVM] Trying Alpine mirror: $MIRROR/{ALPINE_VER}"
        cat > /etc/apk/repositories <<EOF
$MIRROR/{ALPINE_VER}/main
$MIRROR/{ALPINE_VER}/community
EOF
        if apk update && apk add --no-progress $PKGS; then
            INSTALLED=1
            break
        fi
        echo "[AeroVM] Mirror $MIRROR failed; retrying next mirror..."
        sleep 1
    done

    if [ "$INSTALLED" -ne 1 ] || [ ! -x /usr/bin/startxfce4 ]; then
        echo "=================================================================="
        echo "[AeroVM] ERROR: XFCE4 package download failed across all mirrors."
        echo "Check host internet connectivity, then re-run: /root/start_xfce.sh"
        echo "Exit VM anytime: 'poweroff', 'reboot', SDL [X] / Ctrl+Alt+Q, or CLI Ctrl-A x"
        echo "=================================================================="
        exit 1
    fi
    touch /.xfce_installed
    sync
    echo "[AeroVM] XFCE4 installation complete! Launching graphical desktop ..."
fi

mkdir -p /run/dbus /run/udev /run/systemd
dbus-uuidgen --ensure=/etc/machine-id
udevd --daemon 2>/dev/null || /sbin/udevd --daemon 2>/dev/null || true
udevadm trigger --action=add 2>/dev/null || true
udevadm settle --timeout=3 2>/dev/null || true
dbus-daemon --system --fork 2>/dev/null || true
if [ -x /usr/libexec/elogind/elogind ]; then
    /usr/libexec/elogind/elogind --daemon 2>/dev/null || true
elif [ -x /libexec/elogind/elogind ]; then
    /libexec/elogind/elogind --daemon 2>/dev/null || true
fi

exec startx /root/.xinitrc -- :0 vt1 -nolisten tcp
""")
        start_xfce.chmod(0o755)
        install_lifecycle_hooks(rootdir)

        print(f"[4/4] Formatting sparse ext4 root image ({args.size}) -> {out_dir / 'desktop.ext4'}...")
        ext4_path = out_dir / "desktop.ext4"
        if ext4_path.exists():
            ext4_path.unlink()
        subprocess.run(["truncate", "-s", args.size, str(ext4_path)], check=True)
        subprocess.run(
            ["mkfs.ext4", "-q", "-F", "-L", "AEROVM_ROOT", "-E", "root_owner=0:0", "-d", str(rootdir), str(ext4_path)],
            check=True,
        )

    rel_out = os.path.relpath(out_dir, Path.cwd())
    print("\n[Done] XFCE4 Desktop VM assets ready!")
    print("Launch with:")
    print(
        f"  ./build/aerovm \\\n"
        f"    --harts 4 \\\n"
        f"    --ram 0x80000000 \\\n"
        f"    --max-steps 0x7fffffffffffffff \\\n"
        f"    --rtc \\\n"
        f"    --virtio-net \\\n"
        f"    --virtio-fs .:host \\\n"
        f"    --kernel {rel_out}/Image \\\n"
        f"    --initrd {rel_out}/initramfs.cpio \\\n"
        f"    --drive {rel_out}/desktop.ext4 \\\n"
        f"    --bootargs \"console=tty0 console=ttyS0,115200 rdinit=/init\" \\\n"
        f"    --fb 1280x800 \\\n"
        f"    --display sdl"
    )


if __name__ == "__main__":
    main()
