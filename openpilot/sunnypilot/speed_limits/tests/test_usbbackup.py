import errno
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.sunnypilot.speed_limits import usbbackup as usb


@pytest.fixture
def segment(tmp_path, monkeypatch):
  folder = tmp_path / "realdata/0000023b--b4b86194e4--13"
  folder.mkdir(parents=True)
  for name in usb.FILES:
    (folder / name).write_bytes(name.encode())
  archive = tmp_path / "usb/SmartSpeed"
  archive.mkdir(parents=True)
  monkeypatch.setattr(usb, "ARCHIVE", archive)
  monkeypatch.setattr(usb, "STATUS", tmp_path / "status")
  monkeypatch.setattr(usb, "connect", lambda: True)
  monkeypatch.setattr(usb, "MOUNT", SimpleNamespace(is_mount=lambda: True))
  return folder


def test_lock_and_recovery(segment):
  lock = segment / "rlog.lock"
  lock.touch()
  target = usb.ARCHIVE / segment.name
  usb.backup(segment.parent, lambda: True)
  assert not target.exists()
  lock.unlink()
  interrupted = usb.ARCHIVE / (".copy-" + segment.name)
  interrupted.mkdir()
  (interrupted / "rlog.zst").write_bytes(b"partial")
  assert usb.backup(segment.parent, lambda: True) == "ready"
  assert not interrupted.exists()
  assert {f.name: f.read_bytes() for f in target.iterdir()} == {f.name: f.read_bytes() for f in segment.iterdir()}


def test_full_preserves_both_stores_and_resumes(segment, monkeypatch):
  previous = usb.ARCHIVE / "0000023b--b4b86194e4--12"
  previous.mkdir()
  (previous / "rlog.zst").write_bytes(b"old")
  with monkeypatch.context() as m:
    m.setattr(usb.os, "statvfs", lambda _: SimpleNamespace(f_bavail=0, f_frsize=4096))
    with pytest.raises(OSError) as error:
      usb.backup(segment.parent, lambda: True)
    assert error.value.errno == errno.ENOSPC
    assert list(usb.ARCHIVE.iterdir()) == [previous]
    assert (previous / "rlog.zst").read_bytes() == b"old"
  usb.backup(segment.parent, lambda: True)
  assert (usb.ARCHIVE / segment.name / "fcamera.hevc").read_bytes() == b"fcamera.hevc"


def test_interrupted_write_never_publishes(segment, monkeypatch):
  def interrupted(src, dst, size):
    dst.write(b"partial")
    raise OSError(errno.EIO, "unplugged")
  monkeypatch.setattr(usb.shutil, "copyfileobj", interrupted)
  with pytest.raises(OSError):
    usb.archive_segment(segment, usb.ARCHIVE)
  assert not list(usb.ARCHIVE.iterdir())
  assert (segment / "rlog.zst").read_bytes() == b"rlog.zst"


def test_select_only_ext4_on_usb(monkeypatch):
  def probe(*args):
    if args[0] == "lsblk":
      return "/dev/sda disk\n/dev/sda1 part /data\n/dev/sdg disk usb\n/dev/sdg1 part\n/dev/sdg2 part"
    assert Path(args[-1]).name in ("sdg1", "sdg2")
    return "vfat" if args[-1].endswith("1") else "ext4"
  monkeypatch.setattr(usb, "command", probe)
  assert usb.usb_volume() == "/dev/sdg2"
