"""Release package: python tools/make_release.py [version]  ->  release/NFS5PSP-v<version>.zip

Contents: the start scripts, converter/ (with the release EBOOT.PBP: bash proto/build.sh RELEASE=1 ->
build/release/EBOOT.PBP; no debug overlay, debug keys or screenshots), the tools the converter runs,
README.md, LICENSE. Only files tracked by git (plus the converter files and the EBOOT) go in: no game data, no
derived data. The zip is checked for anything that looks like game data before it is written.
"""
import subprocess
import sys
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
VERSION = sys.argv[1] if len(sys.argv) > 1 else "0.1-alpha"
NAME = f"NFS5PSP-v{VERSION}"
FORBIDDEN = (".crp", ".fsh", ".viv", ".bnk", ".mad", ".trk", ".car", ".snd", ".tex", ".img", ".bmp", ".png", ".wav")


def tracked(*paths: str) -> list[Path]:
    out = subprocess.run(["git", "ls-files", *paths], cwd=ROOT, capture_output=True, text=True, check=True).stdout
    return [ROOT / p for p in out.splitlines() if p]


def main() -> None:
    files = tracked("tools") + tracked("converter")
    files += [ROOT / p for p in ("converter/server.py", "converter/run_tool.py", "converter/web/index.html",
                                 "convert.bat", "convert.sh", "convert.command", "README.md", "LICENSE")]
    files = sorted({f for f in files if f.is_file() and f.suffix in ("", ".py", ".html", ".bat", ".sh", ".command",
                                                                      ".md", ".txt", ".json")})
    files = [f for f in files if f.name != "make_unlocked_save.py"]
    eboot = ROOT / "build" / "release" / "EBOOT.PBP"
    if not eboot.is_file():
        sys.exit("build the release EBOOT first: bash proto/build.sh RELEASE=1")
    for f in files:
        if f.suffix.lower() in FORBIDDEN:
            sys.exit(f"refusing to package {f}")
    out = ROOT / "release" / f"{NAME}.zip"
    out.parent.mkdir(exist_ok=True)
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED, compresslevel=9) as z:
        for f in files:
            info = zipfile.ZipInfo.from_file(f, f"{NAME}/{f.relative_to(ROOT).as_posix()}")
            if f.suffix in (".sh", ".command"):
                info.external_attr = 0o100755 << 16
            z.writestr(info, f.read_bytes(), zipfile.ZIP_DEFLATED)
        z.write(eboot, f"{NAME}/converter/EBOOT.PBP")
    print(f"{out}: {len(files) + 1} files, {out.stat().st_size / 2**20:.1f} MB")


if __name__ == "__main__":
    main()
