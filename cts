#!/usr/bin/python3

import sys
import subprocess
from pathlib import Path
import json
import os
import signal
import time
import tempfile
import shutil

#Colors
B='\033[38;5;45m'   
G='\033[38;5;46m'   
Y='\033[38;5;220m'  
R='\033[38;5;203m'  
P='\033[38;5;135m'  
D='\033[1;90m'      
UN='\033[4m'        
RUN='\033[24m'      
N='\033[0m'         

def signal_handler(sig, frame):
    print(f"\n{Y}Operation interrupted. Exiting...{N}")
    sys.exit(0)

signal.signal(signal.SIGINT, signal_handler)

project_dir = Path.cwd()
script_source_dir = Path(__file__).resolve().parent

CONFIG_DIR = project_dir / ".cts"
CONFIG_FILE = CONFIG_DIR / "config.json"

LIB_PATH = script_source_dir / "environment" / "kipr_files" / "libkipr.so"

def get_config():
    if not CONFIG_FILE.exists():
        print(f"{R}Error:{N} Project not configured. Run {B}cts configure{N} first.")
        sys.exit(1)
    try:
        with open(CONFIG_FILE, "r") as f:
            return json.load(f)
    except Exception as e:
        print(f"{R}Error reading config:{N} {e}")
        sys.exit(1)

# def get_cpp_files():
#     cpp_files = list(project_dir.glob("**/*.cpp"))
#     if not cpp_files:
#         print(f"{R}Error:{N} No .cpp source files found in {project_dir}")
#         sys.exit(1)
#     return [str(f.relative_to(project_dir)) for f in cpp_files]



def get_cpp_files():
    cpp_files = []

    for root, dirs, files in os.walk(project_dir, followlinks=True):
        root = Path(root)
        for file in files:
            if file.endswith(".cpp"):
                cpp_files.append(str((root / file).relative_to(project_dir)))

    if not cpp_files:
        print(f"{R}Error:{N} No .cpp source files found in {project_dir}")
        sys.exit(1)

    return cpp_files


def compile_dummy():
    """Compiles natively for macOS without Docker or KIPR libs."""
    data = get_config()
    relative_cpp_paths = get_cpp_files()
    
    output_name = f"{data['CompilerOutput']}_dummy"
    
    print(f"{P}Compiling dummy binary for native host...{N}")
    
    compiler = "clang++" if sys.platform == "darwin" else "g++"
    
    compile_cmd = [
        compiler,
        '-std=c++20',
        *relative_cpp_paths,
        '-o', output_name
    ]

    try:
        result = subprocess.run(compile_cmd, capture_output=True, text=True)
        if result.returncode == 0:
            print(f"{G}Native build successful: {output_name}{N}")
            return True
        else:
            print(f"{R}Native compilation failed!{N}")
            print(f"{D}{result.stderr}{N}")
            return False
    except Exception as e:
        print(f"{R}Execution failed:{N} {e}")
        return False

# def compile_bin():
#     data = get_config()


#     host_project_path = project_dir.resolve()
    
#     host_root = host_project_path.parent
#     container_root = "/home/workspace"
#     container_project_path = f"{container_root}/{host_project_path.name}"

#     # cpp_files = list(project_dir.glob("**/*.cpp"))
    
#     # if not cpp_files:
#     #     print(f"{R}Error:{N} No .cpp source files found in {project_dir}")
#     #     return False
#     # relative_cpp_paths = [str(f.relative_to(project_dir)) for f in cpp_files]

#     relative_cpp_paths = get_cpp_files()

#     print(f"{P}Compiling {len(relative_cpp_paths)} files via cross-compiler...{N}")
#     for path in relative_cpp_paths:
#         print(f"  {D}adding -> {path}{N}")

    
#     compile_cmd = [
#         'docker', 'run', '--rm', 
#         '--volume', f"{host_root}:{container_root}:rw", 
#         '--workdir', container_project_path,
#         'crosscompiler', 
#         'aarch64-linux-gnu-g++', 
#         '-g',
#         '-mcpu=cortex-a53',
#         '-std=c++20'
#     ]

#     compile_cmd.extend(relative_cpp_paths)

#     compile_cmd.extend([
#         '-lkipr', '-lX11', '-lm', '-lz', '-lpthread',
#         '-o', data["CompilerOutput"]
#     ])

#     try:
#         result = subprocess.run(compile_cmd, capture_output=True, text=True)
#         if result.returncode == 0:
#             print(f"{G}Compilation successful: {data['CompilerOutput']}{N}")
#             return True
#         else:
#             print(f"{R}Compilation failed!{N}")

#             print(f"{D}{'='*20} CC ERROR {'='*20}\n{result.stderr}{'='*49}{N}")
#             return False
#     except Exception as e:
#         print(f"{R}Docker execution failed:{N} {e}")
#         return False

# def compile_bin():
#     data = get_config()

#     host_project_path = project_dir.resolve()

#     host_root = Path("/Users/rockyratia/Desktop")   # or whatever root you want to mount

#     container_root = "/workspace"

#     relative_project = host_project_path.relative_to(host_root)

#     container_project_path = f"{container_root}/{relative_project}"

#     # Recreate the project's location inside the container.
#     # container_project_path = (
#     #     f"{container_root}/"
#     #     f"{host_project_path.parent.name}/"
#     #     f"{host_project_path.name}"
#     # )

#     relative_cpp_paths = get_cpp_files()
#     container_cpp_paths = [
#         f"{container_project_path}/{p}" for p in relative_cpp_paths
#     ]

#     print(f"{P}Compiling {len(relative_cpp_paths)} files via cross-compiler...{N}")
#     for path in relative_cpp_paths:
#         print(f"  {D}adding -> {path}{N}")
    
#     print("host_project_path =", host_project_path)
#     print("host_root =", host_root)
#     print("container_project_path =", container_project_path)

#     compile_cmd = [
#         "docker", "run", "--rm",
#         "--volume", f"{host_root}:{container_root}:rw",
#         "--workdir", container_project_path,
#         "crosscompiler",
#         "aarch64-linux-gnu-g++",
#         "-g",
#         "-mcpu=cortex-a53",
#         "-std=c++20",
#     ]

#     compile_cmd.extend(container_cpp_paths)

#     compile_cmd.extend([
#         "-lkipr",
#         "-lX11",
#         "-lm",
#         "-lz",
#         "-lpthread",
#         "-o",
#         data["CompilerOutput"],
#     ])

#     try:
#         result = subprocess.run(compile_cmd, capture_output=True, text=True)
#         if result.returncode == 0:
#             print(f"{G}Compilation successful: {data['CompilerOutput']}{N}")
#             return True
#         else:
#             print(f"{R}Compilation failed!{N}")
#             print(f"{D}{'='*20} CC ERROR {'='*20}\n{result.stderr}{'='*49}{N}")
#             return False
#     except Exception as e:
#         print(f"{R}Docker execution failed:{N} {e}")
#         return False

def compile_bin():
    data = get_config()

    print(f"{P}Preparing temporary build directory (resolving symlinks)...{N}")

    with tempfile.TemporaryDirectory() as tmp:
        tmp_path = Path(tmp)
        build_dir = tmp_path / project_dir.name

        # Copy project while resolving all symlinks
        shutil.copytree(project_dir, build_dir, symlinks=False)

        # Docker paths
        container_root = "/workspace"
        container_project_path = f"{container_root}/{project_dir.name}"

        cpp_files = []
        for root, dirs, files in os.walk(build_dir):
            root = Path(root)
            for file in files:
                if file.endswith(".cpp"):
                    cpp_files.append(str((root / file).relative_to(build_dir)))

        if not cpp_files:
            print(f"{R}Error:{N} No .cpp source files found.")
            return False

        print(f"{P}Compiling {len(cpp_files)} files via cross-compiler...{N}")
        for path in cpp_files:
            print(f"  {D}adding -> {path}{N}")

        # Convert to container absolute paths
        container_cpp_files = [
            f"{container_project_path}/{path}"
            for path in cpp_files
        ]

        compile_cmd = [
            "docker", "run", "--rm",
            "--volume", f"{tmp_path}:{container_root}:rw",
            "--workdir", container_project_path,
            "crosscompiler",
            "aarch64-linux-gnu-g++",
            "-g",
            "-mcpu=cortex-a53",
            "-std=c++20",
        ]

        compile_cmd.extend(container_cpp_files)

        compile_cmd.extend([
            "-lkipr",
            "-lX11",
            "-lm",
            "-lz",
            "-lpthread",
            "-o",
            data["CompilerOutput"],
        ])

        try:
            result = subprocess.run(
                compile_cmd,
                capture_output=True,
                text=True
            )

            if result.returncode == 0:
                print(f"{G}Compilation successful: {data['CompilerOutput']}{N}")

                # Copy binary back to real project
                built_binary = build_dir / data["CompilerOutput"]
                output_binary = project_dir / data["CompilerOutput"]

                if built_binary.exists():
                    shutil.copy2(built_binary, output_binary)

                return True

            else:
                print(f"{R}Compilation failed!{N}")
                print(f"{D}{'='*20} CC ERROR {'='*20}\n{result.stderr}{'='*49}{N}")
                return False

        except Exception as e:
            print(f"{R}Docker execution failed:{N} {e}")
            return False

def setup_robot_libs():
    data = get_config()
    if not LIB_PATH.exists():
        print(f"{R}Error:{N} Shared library not found at {D}{LIB_PATH}{N}")
        return False

    print(f"{B}Verifying robot system libraries...{N}")
    check_cmd = f"sshpass -p '{data['SSHPass']}' ssh -o ConnectTimeout=5 {data['User']}@{data['TargetIP']} 'ls /usr/lib/libkipr.so'"
    
    status = subprocess.run(check_cmd, shell=True, capture_output=True)
    if status.returncode != 0:
        print(f"{Y}libkipr.so not in robot path. Installing to /usr/lib/...{N}")
        
        scp_cmd = f"sshpass -p '{data['SSHPass']}' scp {LIB_PATH} {data['User']}@{data['TargetIP']}:/tmp/libkipr.so"
        if subprocess.run(scp_cmd, shell=True).returncode != 0:
            print(f"{R}Failed to upload library to /tmp{N}")
            return False
        
        install_cmd = (
            f"sshpass -p '{data['SSHPass']}' ssh -tt {data['User']}@{data['TargetIP']} "
            f"'echo {data['SSHPass']} | sudo -S mv /tmp/libkipr.so /usr/lib/ && "
            f"echo {data['SSHPass']} | sudo -S ldconfig'"
        )
        if subprocess.run(install_cmd, shell=True).returncode != 0:
            print(f"{R}Failed to install library (sudo error).{N}")
            return False
        print(f"{G}Library successfully installed.{N}")
    return True

def deploy():
    data = get_config()
    if not (project_dir / data["CompilerOutput"]).exists():
        print(f"{R}Error:{N} No binary found. Run compile first.")
        return False

    if not setup_robot_libs(): return False

    print(f"{B}Uploading binary to {data['TargetIP']}...{N}")
    scp_cmd = [
        'sshpass', '-p', data["SSHPass"], 
        'scp', data["CompilerOutput"], 
        f"{data['User']}@{data['TargetIP']}:{data['UploadPath']}"
    ]
    
    if subprocess.run(scp_cmd).returncode == 0:
        print(f"{G}Deployment successful.{N}")
        return True
    print(f"{R}Deployment failed.{N}")
    return False

def run_remote():
    data = get_config()
    print(f"{Y}Executing remote: {data['UploadPath']}/{data['CompilerOutput']}{N}")
    remote_cmd = (
        f"sshpass -p '{data['SSHPass']}' ssh -tt {data['User']}@{data['TargetIP']} "
        f"'export DISPLAY=:0 && {data['UploadPath']}/{data['CompilerOutput']}'"
    )
    os.system(remote_cmd)

def ssh_to_target():
    data = get_config()
    print(f"{B}Connecting to {data['TargetIP']}...{N}")
    ssh_cmd = f"sshpass -p '{data['SSHPass']}' ssh -o ConnectTimeout=5 {data['User']}@{data['TargetIP']}"
    os.system(ssh_cmd)

def is_target_reachable(ip, timeout=1):
    try:
        if sys.platform == "darwin":
            cmd = ['ping', '-c', '1', '-t', str(timeout), ip]
        else:
            cmd = ['ping', '-c', '1', '-W', str(timeout), ip]
        result = subprocess.run(cmd, capture_output=True, text=True)
        return result.returncode == 0
    except Exception:
        return False

def wait_for_state(ip, want_reachable, poll_interval=2):
    label = "reachable" if want_reachable else "unreachable"
    verb = "Waiting for" if want_reachable else "Waiting for"
    while True:
        reachable = is_target_reachable(ip)
        if reachable == want_reachable:
            return
        status = f"{D}[{time.strftime('%H:%M:%S')}] target still {'unreachable' if want_reachable else 'reachable'}, waiting for {label}...{N}"
        print(f"\r{status}", end="", flush=True)
        time.sleep(poll_interval)

def autodeploy():
    data = get_config()
    ip = data["TargetIP"]

    print(f"{B}Autodeploy watching {UN}{ip}{RUN}{N}")

    try:
        while True:
            print(f"\n{Y}Waiting for target to become reachable...{N}")
            wait_for_state(ip, want_reachable=True)
            print(f"\n{G}Target reachable! Building and deploying...{N}")

            if compile_bin():
                deploy()
            else:
                print(f"{R}Skipping deploy due to compile failure.{N}")

            print(f"\n{Y}Waiting for target to disconnect before watching again...{N}")
            wait_for_state(ip, want_reachable=False)
            print(f"\n{D}Target disconnected.{N}")
    except KeyboardInterrupt:
        print(f"\n{Y}Autodeploy stopped.{N}")

def configure():
    print(f"{B}Configuring project in:{N} {D}{project_dir}{N}")
    if not CONFIG_DIR.exists():
        CONFIG_DIR.mkdir(parents=True)
    
    if not CONFIG_FILE.exists():
        default_config = {
            "TargetIP": "veil.local",
            "CPPName": "main.cpp",
            "User": "user",
            "SSHPass": "user",
            "CompilerOutput": "main",
            "UploadPath": "/home/user/Desktop"
        }
        with open(CONFIG_FILE, "w") as f:
            json.dump(default_config, f, indent=4)
    
    os.system(f"nano {CONFIG_FILE}")

if __name__ == "__main__":
    if len(sys.argv) < 2:
        if compile_bin():
            if deploy():
                run_remote()
        sys.exit(0)

    cmd = sys.argv[1].lower()
    if cmd == "push":
        if compile_bin():
            deploy()
        sys.exit(0)
    if cmd == "compile":
        compile_bin()
    elif cmd == "deploy":
        deploy()
    elif cmd == "run":
        run_remote()
    elif cmd == "dummy":
        compile_dummy()
    elif cmd == "ssh":
        ssh_to_target()
    elif cmd == "autodeploy":
        autodeploy()
    elif cmd == "configure":
        configure()
    elif cmd == "edit":
        if CONFIG_FILE.exists():
            os.system(f"nano {CONFIG_FILE}")
        else:
            print(f"{R}No config found.{N}")
    elif cmd == "--help" or cmd == "help":
        print(f"{B}CTS Commands:{N}")
        print(f"  {G}(no args){N} - Full cycle: Compile, Deploy, and Run.")
        print(f"  {G}compile{N}   - Cross-compile.")
        print(f"  {G}deploy{N}    - Verify lib and upload binary.")
        print(f"  {G}run{N}       - Execute on target.")
        print(f"  {G}ssh{N}       - Open terminal on target.")
        print(f"  {G}autodeploy{N} - Watch for target reachability, build+deploy on connect, repeat.")
        print(f"  {G}configure{N} - Initialize/Edit config.")
        print(f"  {G}push{N}      - COmpiles and deploys the code without running.")
    else:
        print(f"{R}Unknown command:{N} {cmd}")