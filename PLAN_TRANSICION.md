# Plan de Transición: Proyecto NVIDIA Isaac Sim + ROS 2 (UR3)

Repositorio oficial: `https://github.com/SebasEng/investigacion_NVIDIA_UR3.git`

---

## Instrucciones rápidas para Antigravity (en cualquier PC)

Cuando abras este repositorio en Antigravity en una de las computadoras del proyecto, **indícale en el primer mensaje en qué máquina estás**:

* **Si estás en la PC Antigua (Origen):** dile *"Estoy en la PC antigua, ejecuta la Fase 1 de `PLAN_TRANSICION.md`"* → El agente hará el inventario automático de Isaac Sim y `wsl -d ROS2-Jammy`, traerá tus códigos Python/ROS 2 al repositorio, documentará las versiones/variables de entorno y hará commit + push.
* **Si estás en la PC Nueva (Destino):** dile *"Estoy en la PC nueva, ejecuta la Fase 2 de `PLAN_TRANSICION.md`"* → El agente comparará las versiones instaladas contra el inventario de la PC antigua, configurará WSL2/ROS 2 y verificará la comunicación Isaac Sim ↔ ROS 2.

---

## Estrategia General de Migración (3 Pilares)

1. **Código Python y paquetes ROS 2 → GitHub (este repositorio)**
   * Todo el código fuente (`src/`, scripts de Isaac Sim, scripts de telemetría/control, launch files, `requirements.txt`) vive en GitHub.
   * Nunca se suben carpetas compiladas (`build/`, `install/`, `log/`) ni respaldos pesados (`.tar`, `.vhdx`); ya están excluidos en `.gitignore`.
2. **Entorno `wsl -d ROS2-Jammy` → Clonación 1:1 o instalación limpia**
   * **Opción A (Recomendada / Rápida):** Exportar la distro completa con `wsl --export` e importarla en la PC nueva con `wsl --import`. Conserva exactamente el mismo Ubuntu, ROS 2, librerías Python y configuración.
   * **Opción B (Limpia):** Instalar Ubuntu 22.04 + ROS 2 Humble desde cero usando las listas de paquetes (`apt`, `pip`, `rosdep`) generadas en la Fase 1 y luego clonar este repo.
3. **Escenas y assets de Isaac Sim (`.usd`, URDF, mallas)**
   * Empaquetar las escenas en la PC antigua con **File → Collect Asset** de Isaac Sim para evitar rutas absolutas rotas (`C:\Users\...`).
   * Si el paquete pesa `< 100 MB`, puede subirse al repo; si es más pesado, transferir por USB / Drive / OneDrive.

---

## Fase 1: En la PC Antigua (Origen)

### Paso 1.1 — Inventario automático del entorno
Ejecutar estos comandos de solo lectura (en PowerShell y dentro de WSL) y llenar la **Tabla de Inventario** al final de este documento:

```powershell
# 1. En PowerShell (Windows)
wsl -l -v
Get-Content "$env:USERPROFILE\.wslconfig" -ErrorAction SilentlyContinue
nvidia-smi --query-gpu=name,driver_version --format=csv
```

```bash
# 2. Dentro de WSL (wsl -d ROS2-Jammy)
cat /etc/os-release | grep PRETTY_NAME
echo "ROS_DISTRO=$ROS_DISTRO"
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
echo "FASTRTPS_DEFAULT_PROFILES_FILE=$FASTRTPS_DEFAULT_PROFILES_FILE"
echo "CYCLONEDDS_URI=$CYCLONEDDS_URI"
tail -n 40 ~/.bashrc
python3 --version
pip list > ~/pip_requirements_old_pc.txt
dpkg --get-selections | grep ros- > ~/ros_apt_packages_old_pc.txt
ls -la ~
```

También registrar la **versión exacta de Isaac Sim** (desde el launcher, la barra de título o el archivo `VERSION` en la carpeta de instalación de Isaac Sim).

### Paso 1.2 — Migrar códigos locales de `wsl -d ROS2-Jammy` a este repo
1. Localizar los workspaces/carpetas con códigos Python y paquetes ROS 2 dentro de `wsl -d ROS2-Jammy` (ej. `~/ros2_ws/src`, `~/scripts`, etc.).
2. Copiar únicamente el código fuente (sin `build/`, `install/`, `log/` ni `__pycache__/`) a este repositorio bajo una estructura ordenada, por ejemplo:
   * `codigos_prueba/` → scripts que corren en el Script Editor de Isaac Sim.
   * `ros2_ws/src/` → paquetes y nodos ROS 2 en Python.
   * `env_config/` → copia de `.wslconfig`, fragmento relevante de `.bashrc`, `pip_requirements_old_pc.txt` y `ros_apt_packages_old_pc.txt`.
3. Verificar con `git status` que no haya archivos basura ni binarios pesados.

### Paso 1.3 — Empaquetar escenas de Isaac Sim
1. Abrir cada escena principal del UR3 en Isaac Sim.
2. Usar **Collect Asset** para guardar una copia autocontenida (`.usd` + texturas + mallas con rutas relativas).
3. Transferir la carpeta empaquetada a la PC nueva (por GitHub si es ligera, o por USB/Drive si pesa > 100 MB).

### Paso 1.4 — Exportar `ROS2-Jammy` (si se elige Opción A)
En PowerShell (cerrando primero cualquier terminal de WSL):
```powershell
wsl --shutdown
wsl --export ROS2-Jammy D:\Backup_WSL\ROS2-Jammy.tar
```
Copiar `ROS2-Jammy.tar` y `%USERPROFILE%\.wslconfig` a una USB o disco externo para llevarlos a la PC nueva.

### Paso 1.5 — Subir cambios a GitHub
```powershell
git add .
git commit -m "docs/feat: add old PC inventory and ROS2 Python scripts"
git push
```

---

## Fase 2: En la PC Nueva (Destino)

### Paso 2.1 — Clonar el repositorio y actualizar
```powershell
git clone https://github.com/SebasEng/investigacion_NVIDIA_UR3.git
cd investigacion_NVIDIA_UR3
git pull origin main
```

### Paso 2.2 — Verificar compatibilidad con la PC Antigua
Comparar la **Tabla de Inventario** de la PC Antigua contra la PC Nueva:
* **Versión de Isaac Sim:** Verificar si coincide (nota: `codigos_prueba/publisher_ur3_isaac.py` usa `from isaacsim.core.prims import Articulation, XFormPrim`, propio de Isaac Sim 4.5+). Si la PC nueva tiene una versión distinta, revisar cambios en `isaacsim.ros2.bridge`.
* **GPU y Drivers NVIDIA:** Verificar `nvidia-smi`.
* **`.wslconfig`:** Copiar la configuración de red (ej. `networkingMode=mirrored` si se usaba en la PC antigua) a `%USERPROFILE%\.wslconfig`.

### Paso 2.3 — Restaurar `ROS2-Jammy` en WSL2

* **Opción A (Importar el `.tar` de la PC Antigua — Recomendada):**
  ```powershell
  mkdir C:\WSL\ROS2-Jammy
  wsl --import ROS2-Jammy C:\WSL\ROS2-Jammy D:\Backup_WSL\ROS2-Jammy.tar
  wsl -d ROS2-Jammy
  ```
  *(Nota: si al importar entra como `root`, configurar tu usuario por defecto en `/etc/wsl.conf` con `[user]\ndefault=<tu_usuario>` y ejecutar `wsl --shutdown`).*

* **Opción B (Instalación limpia):**
  Instalar Ubuntu 22.04 en WSL2, instalar ROS 2 Humble, instalar los paquetes listados en `env_config/ros_apt_packages_old_pc.txt` y `env_config/pip_requirements_old_pc.txt`, y aplicar las variables de `.bashrc`.

### Paso 2.4 — Compilar el workspace desde GitHub
Dentro de `wsl -d ROS2-Jammy` (accediendo al repo clonado o clonándolo dentro de WSL para mejor rendimiento de I/O):
```bash
# Recomendado: clonar el repo dentro del filesystem nativo de Linux en WSL (~/)
git clone https://github.com/SebasEng/investigacion_NVIDIA_UR3.git ~/investigacion_NVIDIA_UR3
cd ~/investigacion_NVIDIA_UR3/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### Paso 2.5 — Restaurar escenas de Isaac Sim y probar comunicación
1. Copiar las escenas empaquetadas (`.usd`) en la PC nueva y abrir la escena del UR3 en Isaac Sim.
2. Confirmar que el robot carga sin referencias rotas en `/World/ur3` y que la extensión `isaacsim.ros2.bridge` está habilitada.
3. Dar **Play** en Isaac Sim y ejecutar `codigos_prueba/publisher_ur3_isaac.py` en el Script Editor.
4. En `wsl -d ROS2-Jammy`, verificar recepción de tópicos:
   ```bash
   ros2 topic list
   ros2 topic echo /joint_states --once
   ros2 topic echo /ur3/ee_pose --once
   ```
5. Si no aparecen tópicos entre Windows (Isaac Sim) y WSL2 (ROS 2), revisar:
   * Que `ROS_DOMAIN_ID` sea idéntico en Windows y WSL2.
   * Que `RMW_IMPLEMENTATION` coincida (FastDDS vs CycloneDDS).
   * Reglas del Firewall de Windows / `networkingMode=mirrored` en `.wslconfig`.

---

## Tabla de Inventario (Completar en Fase 1 y Fase 2)

| Parámetro | PC Antigua (Origen) | PC Nueva (Destino) |
| :--- | :--- | :--- |
| **Sistema Operativo** | Windows 11 Pro for Workstations (10.0.26300, Build 26300) | Windows 11 Education (10.0.26200, Build 26200) |
| **GPU / Driver NVIDIA** | NVIDIA RTX 4000 SFF Ada Generation / Driver `560.94` | NVIDIA RTX Pro 6000 Blackwell (49 GB VRAM) / Driver `596.86` (CUDA `13.2`) |
| **Versión de Isaac Sim** | `5.0.0-rc.45+release.23960.184afb15.gl` (`C:\isaac-sim`) | `6.2.0-rc.14+release.52805.02189a84.gl` (`E:\isaacsim`; incluye `humble` y `jazzy` en `isaacsim.ros2.core`) |
| **Distro WSL2 (`wsl -l -v`)** | `ROS2-Jammy` (WSL 2, default, usuario `investigacionnvidia`, `systemd=true`) | No aplicable (VM VMware `VMware20,1` sin virtualización anidada); se usa **ROS 2 Humble nativo en Windows vía Pixi + RoboStack** (`pixi.toml`) |
| **Ubuntu / ROS 2 Distro** | Ubuntu 22.04.5 LTS / ROS 2 `humble` (Python `3.10.12`) | Windows 11 nativo / ROS 2 `humble` Desktop (RoboStack vía Pixi) |
| **`ROS_DOMAIN_ID`** | Default (`0`, no definido explícitamente) | Default (`0`) |
| **`RMW_IMPLEMENTATION`** | Default (`rmw_fastrtps_cpp`, `ROS_LOCALHOST_ONLY=0`) | Default (`rmw_fastrtps_cpp`, `ROS_LOCALHOST_ONLY=0`) |
| **`.wslconfig` (red/memoria)** | No existe `.wslconfig` (NAT por defecto + `netsh portproxy` puertos `7400`, `7410`, `9387` -> WSL2; ver `env_config/portproxy_windows_old_pc.txt`) | No existe aún (recomendado: `networkingMode=mirrored` en `%USERPROFILE%\.wslconfig`) |
| **Ruta códigos ROS 2 en WSL** | `~/ros2_ws/src/ur3_control_system` + 5 scripts sueltos en `~/` | Objetivo: `~/investigacion_NVIDIA_UR3/ros2_ws/src/ur3_control_system` |
| **Ruta escenas `.usd` Isaac Sim** | `Desktop\UR3_GRIPPER_V13.usd`, `Desktop\HERNY\UR3_Hand-E_twin_HERNY.usd`, `Desktop\modelo_ejemplo_bueno.usd`, `Desktop\VERSIONES SEBAS\` | Ya transferidas en `Desktop\Collected_UR3_GRIPPER_V13`, `Desktop\Collected_UR3_Hand-E_twin_HERNY`, `Desktop\Collected_modelo_ejemplo_bueno` |
| **Peso aprox. escenas / WSL `.tar`** | Escenas `.usd` sueltas `< 1 MB` (sin *Collect Asset*); `ROS2-Jammy` `ext4.vhdx` = `7.23 GB` | Escenas *Collected*: ~9.06 MB c/u; `.tar` descartado por peso (se usará Opción B limpia) |

---

## Checklist de Progreso

- [x] Limpiar repositorio y subir `PLAN_TRANSICION.md` + `.gitignore`
- [x] **PC Antigua:** Completar inventario de versiones y configuración
- [x] **PC Antigua:** Subir códigos Python/ROS 2 locales de `wsl -d ROS2-Jammy` (`ros2_ws/src/`, `wsl_scripts/`), `herny/`, `docs/`, `env_config/` y `escenas_usd/` al repo
- [ ] **PC Antigua:** Empaquetar escenas `.usd` de Isaac Sim (*Collect Asset* recomendado para asegurar que no queden referencias locales rotas)
- [x] **PC Antigua:** Exportar `ROS2-Jammy.tar` en `D:\Backup_WSL\ROS2-Jammy.tar` (Opción A; fuera de Git por límite de 100 MB de GitHub)
- [x] **PC Nueva:** Clonar repo e instalar ROS 2 Humble (nativo en Windows vía Pixi + RoboStack, `ur3_control_system` compilado)
- [ ] **PC Nueva:** Cargar escenas `.usd` en Isaac Sim sin referencias rotas
- [ ] **PC Nueva:** Verificar `/joint_states` y `/ur3/ee_pose` en tiempo real entre Isaac Sim y ROS 2
