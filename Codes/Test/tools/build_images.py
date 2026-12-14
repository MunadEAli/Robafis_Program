"""Build the three MegaPi sketches and record the source and image digests."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
IDE_CLI = Path("/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli")
SOURCES = {
    "hw_robot": "src/hwtest/motion/robot.cpp",
    "usb_delivery": "src/delivery/usb_delivery.cpp",
    "hw_team": "src/hwtest/motion/team_robot.cpp",
}


def source_files(name):
    dependencies = [ROOT / SOURCES[name], ROOT / "platformio.ini"]
    dependencies.extend((ROOT / "include").glob("*.h"))
    dependencies.extend((ROOT / "src/core").glob("*.h"))
    if name != "usb_delivery":
        dependencies.extend((ROOT / "src/hwtest/common").glob("desk_io.*"))
    return sorted(dependencies)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def export(directory, images, compiler):
    directory.mkdir(parents=True, exist_ok=True)
    records = {}
    for name in SOURCES:
        image = directory / (name + ".hex")
        shutil.copyfile(images[name], image.with_suffix(".hex.new"))
        os.replace(image.with_suffix(".hex.new"), image)
        records[name] = {
            "sha256": digest(image),
            "sources": {str(p.relative_to(ROOT)): digest(p) for p in source_files(name)},
        }
    manifest = directory / "manifest.json"
    manifest.write_text(json.dumps({"compiler": compiler, "images": records}, indent=2) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / "firmware")
    parser.add_argument("--pio", help="Path to PlatformIO. Defaults to Arduino CLI if omitted.")
    args = parser.parse_args()
    if args.pio:
        subprocess.run([args.pio, "run", *(v for env in SOURCES for v in ("-e", env))], cwd=ROOT, check=True)
        export(args.output, {env: ROOT / ".pio/build" / env / "firmware.hex" for env in SOURCES}, "PlatformIO")
        return
    tool = shutil.which("arduino-cli") or IDE_CLI
    if not Path(tool).is_file():
        parser.exit(1, "Install the Arduino IDE or arduino-cli with the Arduino AVR Boards package.\n")
    candidates = [
        ROOT / ".pio/libdeps/hw_robot/MakeBlock Drive Updated",
        Path.home() / "Documents/Arduino/libraries/MakeBlockDrive",
    ]
    library = next((p for p in candidates if (p / "src/MeMegaPi.h").is_file()), None)
    if library is None:
        parser.exit(1, "Install the Makeblock library listed in platformio.ini.\n")
    with tempfile.TemporaryDirectory(prefix="colony-build-") as directory:
        tmp = Path(directory)
        outputs = {}
        for name, source in SOURCES.items():
            sketch = tmp / name
            sketch.mkdir()
            (sketch / (name + ".ino")).touch()
            shutil.copy(ROOT / source, sketch)
            for header in (ROOT / "include").glob("*.h"):
                shutil.copy(header, sketch)
            if name != "usb_delivery":
                for file in (ROOT / "src/hwtest/common").glob("desk_io.*"):
                    shutil.copy(file, sketch)
            core = sketch / "src/core"
            shutil.copytree(ROOT / "src/core", core)
            for cpp in sketch.glob("*.cpp"):
                cpp.write_text(cpp.read_text().replace('#include "core/', '#include "src/core/'))
            for header in core.glob("*.h"):
                content = header.read_text().replace('#include "core/', '#include "')
                header.write_text(content.replace('#include "config.h"', '#include "../../config.h"'))
            out = tmp / (name + "-out")
            subprocess.run(
                [str(tool), "compile", "--fqbn", "arduino:avr:mega:cpu=atmega2560",
                 "--library", str(library), "--build-path", str(tmp / (name + "-cache")),
                 "--output-dir", str(out), str(sketch)], check=True)
            outputs[name] = out / (name + ".ino.hex")
        export(args.output, outputs, "Arduino CLI")


if __name__ == "__main__":
    main()
