"""Mirror closed loggerd segments to a removable ext4 volume for Smart Speed."""
import errno
import os
import re
import shutil
import subprocess
import time
from pathlib import Path

MOUNT = Path("/data/tmp/smartspeed-usb")
ARCHIVE = MOUNT / "SmartSpeed"
STATUS = Path("/dev/shm/smartspeed-usb")
FILES = ("rlog.zst", "qlog.zst", "fcamera.hevc", "ecamera.hevc")
SEGMENT = re.compile(r"[0-9a-f]{8}--[0-9a-f]{10}--[0-9]+")
RESERVE = 64 * 1024 * 1024


def command(*args):
  return subprocess.check_output(args, timeout=15, text=True, stderr=subprocess.DEVNULL).strip()


def usb_volume():
  # Only accept one unmounted ext4 filesystem on a USB disk. Never guess
  # between drives, mount the internal UFS, or format an unknown filesystem.
  rows = [line.split() for line in command("lsblk", "-nrpo", "NAME,TYPE,TRAN,MOUNTPOINT").splitlines()]
  disks = [row[0] for row in rows if len(row) >= 3 and row[1:3] == ["disk", "usb"] and re.fullmatch(r"/dev/sd[a-z]+", row[0])]
  if not disks:
    return None
  if len(disks) != 1:
    raise ValueError("multiple USB disks")
  disk = disks[0]
  parts = [row[0] for row in rows if re.fullmatch(disk + r"\d+", row[0])]
  volumes = []
  for row in rows:
    dev = row[0]
    if dev not in (parts or [disk]) or len(row) > (2 if parts else 3):
      continue
    try:
      if command("sudo", "-n", "blkid", "-p", "-s", "TYPE", "-o", "value", dev) == "ext4":
        volumes.append(dev)
    except subprocess.CalledProcessError:
      continue
  if len(volumes) != 1:
    raise ValueError("expected one available ext4 volume")
  return volumes[0]


def unmount():
  if MOUNT.is_mount():
    command("sudo", "-n", "umount", str(MOUNT))


def connect():
  MOUNT.mkdir(exist_ok=True)
  if MOUNT.is_symlink():
    raise ValueError("unexpected mount path")
  if MOUNT.is_mount():
    # A hot-unplugged filesystem can remain mounted with a dead block device.
    dev = MOUNT.stat().st_dev
    if not Path(f"/sys/dev/block/{os.major(dev)}:{os.minor(dev)}").exists():
      unmount()
  if not MOUNT.is_mount():
    volume = usb_volume()
    if volume is None:
      return False
    command("sudo", "-n", "mount", "-t", "ext4", "-o", "nosuid,nodev,noexec", volume, str(MOUNT))
  if not MOUNT.is_mount():
    raise OSError("USB not mounted")
  if not ARCHIVE.exists():
    command("sudo", "-n", "install", "-d", "-m", "755", "-o", str(os.getuid()), "-g", str(os.getgid()), str(ARCHIVE))
  if ARCHIVE.is_symlink() or not ARCHIVE.is_dir():
    raise ValueError("unexpected archive path")
  return True


def snapshot(folder):
  if folder.is_symlink() or any(folder.glob("*.lock")):
    return None
  try:
    sizes = {name: (folder / name).stat().st_size for name in FILES}
  except FileNotFoundError:
    return None
  return sizes if all(sizes.values()) else None


def sync_dir(folder):
  fd = os.open(folder, os.O_DIRECTORY | os.O_RDONLY)
  try:
    os.fsync(fd)
  finally:
    os.close(fd)


def archive_segment(source, archive):
  """Only an fsynced, complete folder becomes visible to downloads."""
  target = archive / source.name
  if target.exists():
    return
  sizes = snapshot(source)
  if not sizes:
    return
  pending = archive / (".copy-" + source.name)
  stat = os.statvfs(archive)
  if stat.f_bavail * stat.f_frsize < sum(sizes.values()) + RESERVE:
    raise OSError(errno.ENOSPC, "USB full")
  pending.mkdir()
  try:
    for name, size in sizes.items():
      with (source / name).open("rb") as src, (pending / name).open("xb") as dst:
        shutil.copyfileobj(src, dst, 1024 * 1024)
        dst.flush()
        os.fsync(dst.fileno())
        if dst.tell() != size:
          raise OSError("segment changed during backup")
    if snapshot(source) != sizes:
      return
    sync_dir(pending)
    pending.rename(target)
    sync_dir(archive)
  finally:
    if pending.exists():
      shutil.rmtree(pending)


def report(state):
  temp = STATUS.with_suffix(".tmp")
  temp.write_text(state + "\n")
  temp.replace(STATUS)


def backup(root, enabled):
  if not enabled():
    unmount()
    return "off"
  if not connect():
    return "missing"
  # Recover space from a power loss even if loggerd already evicted the source.
  for item in ARCHIVE.iterdir():
    if item.name.startswith(".copy-") and SEGMENT.fullmatch(item.name[6:]):
      shutil.rmtree(item)
  folders = [p for p in root.iterdir() if SEGMENT.fullmatch(p.name) and not (ARCHIVE / p.name).exists() and not any(p.glob("*.lock"))]
  if folders:
    report("copying")
  for folder in sorted(folders, key=lambda p: (p.name.rsplit("--", 1)[0], int(p.name.rsplit("--", 1)[1]))):
    if not enabled():
      unmount()
      return "off"
    if not MOUNT.is_mount():
      return "missing"
    try:
      archive_segment(folder, ARCHIVE)
    except FileNotFoundError:
      if folder.exists():
        raise
      # The internal deleter may win the race for the oldest segment.
  return "ready"


def main():
  from openpilot.common.hardware.hw import Paths
  from openpilot.common.params import Params

  params = Params()
  os.nice(15)
  subprocess.run(["ionice", "-c", "3", "-p", str(os.getpid())], check=False)
  try:
    while True:
      try:
        state = backup(Path(Paths.log_root()), lambda: params.get_bool("UsbDriveBackup"))
      except ValueError:
        state = "unsupported"
      except (OSError, subprocess.SubprocessError) as e:
        state = "full" if getattr(e, "errno", None) in (errno.ENOSPC, errno.EDQUOT) else "error"
        if state == "error":
          try:
            unmount()
          except subprocess.SubprocessError:
            pass
      report(state)
      time.sleep(10)
  finally:
    unmount()


if __name__ == "__main__":
  main()
