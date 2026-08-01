#!/usr/bin/env python3
"""
Zips an FMU staging folder into a .fmu file with correct forward-slash
internal paths. PowerShell's Compress-Archive writes internal zip entry
paths with backslashes on Windows, which violates the zip format spec
(and FMI's validator correctly rejects it).

Usage: python zip_fmu.py <staging_folder> <output.fmu>
Example: python zip_fmu.py BaseUnit_fmu BaseUnit.fmu
"""

import sys
import zipfile
from pathlib import Path


def zip_fmu(staging_dir: str, output_fmu: str):
    staging_path = Path(staging_dir)
    output_path = Path(output_fmu)

    if output_path.exists():
        output_path.unlink()

    with zipfile.ZipFile(output_path, "w", zipfile.ZIP_DEFLATED) as zf:
        for file_path in staging_path.rglob("*"):
            if file_path.is_file():
                # arcname uses forward slashes regardless of host OS
                arcname = file_path.relative_to(staging_path).as_posix()
                zf.write(file_path, arcname)
                print(f"  added: {arcname}")

    print(f"Wrote {output_path} ({output_path.stat().st_size} bytes)")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        print("Usage: python zip_fmu.py <staging_folder> <output.fmu>")
        sys.exit(1)
    zip_fmu(sys.argv[1], sys.argv[2])