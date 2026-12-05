"""Register the pip-installed NVIDIA CUDA DLLs (Windows) before faster-whisper loads."""

import os
import sys

_DLL_HANDLES = []


def register_cuda_dlls():

    nvidia_dir = os.path.join(sys.prefix, "Lib", "site-packages", "nvidia")

    print("\nInitializing CUDA libraries...")

    if not os.path.isdir(nvidia_dir):
        raise RuntimeError(f"NVIDIA package directory not found: {nvidia_dir}")

    found_dlls = []

    for root, _dirs, files in os.walk(nvidia_dir):

        dll_files = [f for f in files if f.lower().endswith(".dll")]

        if not dll_files:
            continue

        _DLL_HANDLES.append(os.add_dll_directory(root))
        os.environ["PATH"] = root + os.pathsep + os.environ["PATH"]
        found_dlls.extend(dll.lower() for dll in dll_files)

    for dll in ("cublas64_12.dll", "cublaslt64_12.dll"):
        if dll not in found_dlls:
            raise RuntimeError(f"Required CUDA DLL missing: {dll}")

    print(f"[CUDA] cuBLAS found, {len(found_dlls)} DLLs registered.")
