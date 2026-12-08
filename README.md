# Project Nexus

Notice: This project no longer actively maintained. Head over to (some unreleased repo) for the newer version.

Project Nexus is a framework designed to bring support for Debian Trixie to the KIPR Wombat controller.

Please note that not all softwares are currently present. The repo is still under construction. Please contact me directly if any licenses are misplaced and/or missing.

Items that need to be added:
 - glass
 - trix

---

## System Architecture

The project consists of the following core components:

* **CTS System (Tasks):** Handles automated building and deployment. Uses cross compilation for efficiency.
    * *Status:* This will need a custom Docker image that will be provided.
* **SHM System (Threadsafing):** Manages shared memory and thread-safe operations.
* **Nexus Library (Controlling):** The core control layer.
* **IFace:** A visual UI built using **Java (Processing) + JNA** to interface directly with LibKipr functions.
    * *Note:* The automated build system and the code is not currently provided.
* **Libwallaby:** Forked from `kipr/libwallaby` and modified to run natively on Debian 13 Raspberry Pi OS (64-bit).
    * *Status:* The camera module (OpenCV) is not functional.
* **Trix (OS Images):** A set of pre-configured, flashable SD card snapshots running Debian 13 for the Raspberry Pi 3B+. 
    * *Status:* The touchscreen and display are pre-configured. Ethernet and Wi-Fi configurations may vary and should be tested after flashing.
    * *Note:* These images are not currently provided.

---

## Getting Started

### Prerequisites & Configuration
Project Nexus is configured for **C/C++** by default. Deployment relies on SCP, with network credentials managed via a local configuration file.

To edit your project configuration (IP address, user, and password for SCP operations):
```bash
cts edit
# OR open the file directly:
nano ./cts/config.json
```

### Creating a New Project
To initialize a project within the Nexus system:
1. Navigate to your new project directory
2. Run the configuration script:
```bash
cd /path/to/your/project
cts configure
```

Note that `cts configure` will use default user details and target location. Remember to adjust the settings by running `cts edit` to fit your system.

### Deploying a Project
To deploy your code to the target device:
1. Navigate to the project directory
2. Run the deployment script:
```bash
cd /path/to/project
cts deploy

# If you want to run the program, through your terminal:
cts

# If you want to send the code without running:
cts push

# If you want to compile the code without sending:
cts compile
```

---
