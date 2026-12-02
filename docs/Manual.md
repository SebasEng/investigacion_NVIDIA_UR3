# Manual de Integración: NVIDIA Isaac Sim, ROS 2 Humble y Manipulador UR3 con Gripper Robotiq Hand-E

**Autor:** Mtro. Julio Antonio Caballero Mora

> **Aviso sobre copia de comandos:**  
> Para evitar errores de sintaxis causados por espacios o saltos de línea automáticos generados al copiar y pegar desde el documento PDF, se recomienda utilizar el archivo complementario de texto plano (`comandos.txt`), donde todos los comandos se encuentran organizados por secciones para su ejecución directa.

---

## Tabla de Contenido

1. [Acceso a la Terminal de Linux (WSL2) desde Windows](#1-acceso-a-la-terminal-de-linux-wsl2-desde-windows)
2. [Enrutamiento de Red para Simulación (FastDDS entre Windows y WSL2)](#2-enrutamiento-de-red-para-simulación-fastdds-entre-windows-y-wsl2)
   - [2.1 Obtención de Direcciones IP](#21-obtención-de-direcciones-ip)
   - [2.2 Configuración de Reglas Portproxy](#22-configuración-de-reglas-portproxy)
3. [Integración y Verificación con NVIDIA Isaac Sim](#3-integración-y-verificación-con-nvidia-isaac-sim)
   - [3.1 Ejecución de Isaac Sim desde PowerShell](#31-ejecución-de-isaac-sim-desde-powershell)
   - [3.2 Activación de la Extensión ROS 2 Bridge](#32-activación-de-la-extensión-ros-2-bridge)
   - [3.3 Prueba de Comunicación Bidireccional (`/clock`)](#33-prueba-de-comunicación-bidireccional-clock)
4. [Montaje del Manipulador UR3 y Efector Final Robotiq Hand-E](#4-montaje-del-manipulador-ur3-y-efector-final-robotiq-hand-e)
   - [4.1 Carga del Brazo Robótico UR3](#41-carga-del-brazo-robótico-ur3)
   - [4.2 Acoplamiento y Vinculación Cinemática del Gripper Robotiq Hand-E](#42-acoplamiento-y-vinculación-cinemática-del-gripper-robotiq-hand-e)
5. [Comprobación del Entorno ROS 2 en Linux (WSL2)](#5-comprobación-del-entorno-ros-2-en-linux-wsl2)

---

## 1. Acceso a la Terminal de Linux (WSL2) desde Windows

Para interactuar con el entorno ROS 2 instalado en el subsistema Linux desde el entorno de Windows:

1. Abra una ventana de **PowerShell** o la aplicación **Windows Terminal**.
2. En la línea de comandos, ejecute la instrucción de acceso a la distribución:
   ```bash
   wsl -d ROS2-Jammy
   ```
3. Presione **Enter**. El prompt cambiará de `PS C:\...>` a la sintaxis interactiva de Linux: `usuario@DESKTOP:...:~$`.

![Ventana de terminal Linux (Ubuntu WSL2) iniciada mediante PowerShell.](figuras/terminal_linux_abierta.png)  
*Figura 1: Ventana de terminal Linux (Ubuntu WSL2) iniciada mediante PowerShell.*

---

## 2. Enrutamiento de Red para Simulación (FastDDS entre Windows y WSL2)

La arquitectura de simulación requiere que NVIDIA Isaac Sim (ejecutándose como binario nativo en Windows) se comunique mediante el protocolo DDS con los nodos de ROS 2 Humble que residen dentro del subsistema Linux (WSL2). Para habilitar el paso de paquetes a través de las interfaces virtuales, se configuran reglas de reenvío con `netsh portproxy`.

### 2.1 Obtención de Direcciones IP

1. Abra la terminal de Linux (siguiendo los pasos de la Sección 1) y consulte su IP asignada:
   ```bash
   hostname -I
   ```
   Tome nota de la primera dirección IP mostrada (por ejemplo, `172.18.254.36`).
2. Abra **PowerShell como Administrador** en Windows:
   - Presione la tecla **Windows** y escriba **PowerShell**.
   - Haga clic derecho sobre el icono de **Windows PowerShell** y seleccione **Ejecutar como Administrador**.
   - Haga clic en **Sí** en la ventana de control de cuentas de usuario (UAC).

### 2.2 Configuración de Reglas Portproxy

**Nota importante:** Las siguientes instrucciones de PowerShell deben ejecutarse **una por una, una a la vez** (presionando *Enter* tras cada línea) y no pegadas en un solo bloque, garantizando que cada variable y regla de red sea registrada correctamente por el sistema.

```powershell
$WSL2_IP = "172.18.254.36"
$Windows_IP = (Get-NetIPAddress -AddressFamily IPv4 | Where-Object { $_.InterfaceAlias -notlike "*vEthernet*" -and $_.IPAddress -notlike "127.*" -and $_.IPAddress -notlike "169.254.*" } | Select-Object -First 1).IPAddress

netsh interface portproxy add v4tov4 listenport=7400 listenaddress=$Windows_IP connectport=7400 connectaddress=$WSL2_IP
netsh interface portproxy add v4tov4 listenport=7410 listenaddress=$Windows_IP connectport=7410 connectaddress=$WSL2_IP
netsh interface portproxy add v4tov4 listenport=9387 listenaddress=$Windows_IP connectport=9387 connectaddress=$WSL2_IP

netsh interface portproxy show v4tov4
```

![Tabla de confirmación de reglas de reenvío de puertos activas en PowerShell.](figuras/portproxy_powershell.png)  
*Figura 2: Tabla de confirmación de reglas de reenvío de puertos activas en PowerShell.*

---

## 3. Integración y Verificación con NVIDIA Isaac Sim

### 3.1 Ejecución de Isaac Sim desde PowerShell

Para iniciar el simulador desde su ruta de instalación raíz:

1. Abra PowerShell y navegue a la carpeta del binario:
   ```powershell
   cd C:\isaac-sim
   .\isaac-sim.bat
   ```
2. **Nota:** Si Isaac Sim no carga a la primera ejecución con el comando, cierre la consola y repita el paso una segunda vez para completar la carga y compilación de los shaders de la GPU.

### 3.2 Activación de la Extensión ROS 2 Bridge

1. En la barra de menú superior de Isaac Sim, vaya a **Window → Extensions**.
2. En el buscador superior izquierdo, escriba `ros2.bridge`.
3. Habilite las casillas **ENABLE** y **AUTOLOAD**.

![Panel de extensiones de Isaac Sim con el plugin ROS 2 Bridge habilitado.](figuras/ros2_bridge_extension.png)  
*Figura 3: Panel de extensiones de Isaac Sim con el plugin ROS 2 Bridge habilitado.*

### 3.3 Prueba de Comunicación Bidireccional (`/clock`)

1. En Isaac Sim, genere el publicador de reloj mediante: **Tools → Robotics → ROS 2 OmniGraphs → Clock** y presione **OK**.
2. Presione el botón de reproducción **Play** (▶) en la barra lateral izquierda del visor.
3. Abra la terminal de Linux (Sección 1).
4. Compruebe que el tópico está activo y lea el flujo de datos:
   ```bash
   ros2 topic list
   ros2 topic echo /clock
   ```

![Salida de terminal en WSL2 mostrando la recepción continua de timestamps del tópico /clock.](figuras/ros2_clock_echo.png)  
*Figura 4: Salida de terminal en WSL2 mostrando la recepción continua de timestamps del tópico `/clock`.*

---

## 4. Montaje del Manipulador UR3 y Efector Final Robotiq Hand-E

El procedimiento implementado para el ensamble del brazo robótico y su herramienta terminal se fundamenta en el método de reemparentamiento y acoplamiento cinemático documentado por Hafeez Jimoh en su guía técnica: <https://www.youtube.com/watch?v=SnwczvOpZOs>. A través de este flujo de trabajo se prescinde de extensiones externas, asegurando una jerarquía USD limpia y modular en NVIDIA Isaac Sim.

### 4.1 Carga del Brazo Robótico UR3

1. En la pestaña inferior **Content Browser**, localice el asset USD del robot en el servidor de Assets:  
   `Isaac/Robots/UniversalRobots/ur3/ur3.usd`
2. Arrastre el archivo `ur3.usd` directamente a la jerarquía `/World` dentro del panel **Stage** o al visor central.

![Localización del archivo USD del UR3 en el Content Browser.](figuras/ur3_content.png)  
*Figura 5: Localización del archivo USD del UR3 en el Content Browser.*

![UR3 instanciado en el visor central.](figuras/ur3_visor.png)  
*Figura 6: UR3 instanciado en el visor central.*

### 4.2 Acoplamiento y Vinculación Cinemática del Gripper Robotiq Hand-E

#### 4.2.1 Carga e Inserción del Efector Final

1. En el **Content Browser**, localice la versión editable de la pinza paralela:  
   `Isaac/Robots/Robotiq/Hand-E/Robotiq_Hand_E_edit.usd`
2. Arrastre el prim `Robotiq_Hand_E_edit` al panel **Stage**, situándolo dentro del nivel superior `/World`. Inicialmente, el gripper aparecerá solapado en el origen del robot.

![Jerarquía inicial en el panel Stage con el UR3 y el gripper instanciados bajo /World.](figuras/imagen_1_jerarquia_stage.png)  
*Figura 7: Jerarquía inicial en el panel Stage con el UR3 y el gripper instanciados bajo `/World`.*

#### 4.2.2 Alineación por Reemparentamiento (Reparenting)

1. Configure el comportamiento de transformación de la escena: diríjase a la barra de menú superior en **Edit → Preferences**.
2. En la ventana emergente, seleccione **Stage** en la barra lateral izquierda y navegue a la sección **Authoring**.
3. En el parámetro **Keep prim world transform when reparenting**, cambie el valor a **Ask**. Esto permitirá elegir dinámicamente si se preserva la pose global o local al mover elementos en el árbol USD.
4. En el panel **Stage**, arrastre el prim completo `Robotiq_Hand_E_edit` dentro de la jerarquía de la brida del robot:  
   `/World/ur3/wrist_3_link/ft_frame` (o `wrist_3_link`).
5. En el cuadro de diálogo de Isaac Sim, seleccione la opción **Keep prim transform**. La pinza se trasladará a las proximidades de la muñeca del UR3.
6. Vuelva a arrastrar el prim `Robotiq_Hand_E_edit` hacia el nivel raíz `/World`.
7. En el cuadro de diálogo emergente, seleccione esta vez **Inherit parent transform**. Esto conserva las coordenadas relativas adquiridas respecto a la muñeca, pero restaura la pinza como un elemento independiente en la raíz.
8. Con el prim del gripper seleccionado, diríjase al panel inferior **Property → Transform**, y ajuste las rotaciones cartesianas para orientar la brida de acople en contacto rasante con el robot.

![Ajuste de transformación y orientación relativa del prim Robotiq_Hand_E_edit en el panel Property.](figuras/imagen_2_transformacion_gripper.png)  
*Figura 8: Ajuste de transformación y orientación relativa del prim `Robotiq_Hand_E_edit` en el panel Property.*

#### 4.2.3 Vinculación Física Mediante Junta Fija Independiente (Fixed Joint)

Para garantizar la integridad estructural del manipulador y evitar la desconexión del eslabón terminal (`wrist_3_link`) o la caída del gripper por gravedad, se implementó un enlace físico desacoplado que preserva la cadena cinemática original del robot:

1. **Verificación del Joint original de la muñeca 3:** Con la simulación en modo detenido (**Stop**), despliegue en el panel **Stage** la ruta `/World/ur3/joints` y seleccione `wrist_3_joint`. En el panel **Property → Physics**, verifique que **Body 0** corresponda a `/World/ur3/wrist_2_link` y **Body 1** se mantenga asignado estrictamente a `/World/ur3/wrist_3_link`, con la casilla **Joint Enabled** debidamente marcada. Esto asegura que la geometría y la malla (*mesh*) de la muñeca no queden flotantes ni salgan proyectadas.
2. **Creación de la Junta Fija independiente:** En el panel **Stage**, mantenga presionada la tecla `Ctrl` y seleccione simultáneamente los dos eslabones que formarán el acoplamiento mecánico:
   - `/World/ur3/wrist_3_link`
   - `/World/Robotiq_Hand_E_edit/base_link`
   Haga clic derecho sobre cualquiera de los elementos seleccionados y navegue a **Create → Physics → Joint → Fixed Joint**.
3. **Verificación del ensamble:** Se generará un prim denominado `FixedJoint` en el árbol del **Stage**. Al inspeccionar sus propiedades, verifique que **Body 0** vincule a `wrist_3_link` y **Body 1** a `base_link`.
4. **Validación dinámica:** Presione el botón **Play** (▶) en la barra lateral para iniciar el solver de PhysX. Compruebe que tanto el cilindro de la muñeca (*mesh*) como el efector Robotiq Hand-E permanezcan rígidamente unidos y estables sin oscilaciones ni desprendimientos durante la simulación.

![Configuración del Fixed Joint independiente vinculando rígidamente la brida wrist_3_link con la base_link del efector final.](figuras/4.png)  
*Figura 9: Configuración del Fixed Joint independiente vinculando rígidamente la brida `wrist_3_link` con la `base_link` del efector final.*

---

## 5. Comprobación del Entorno ROS 2 en Linux (WSL2)

Para validar la instalación de paquetes y dependencias en la máquina virtual, ejecute el siguiente comando de diagnóstico:

```bash
echo "=== DISTRO DE UBUNTU ===" && lsb_release -d && echo "" && echo "=== DISTRO DE ROS 2 INSTALADA ===" && echo "ROS_DISTRO: $ROS_DISTRO" && echo "" && echo "=== PAQUETES CLAVE DE ROS 2 DESCARGADOS ===" && dpkg -l | grep -E "ros-humble-(desktop|core|ros-base|vision-msgs|ackermann-msgs)" && echo "" && echo "=== COMANDO ROS2 ===" && which ros2
```

![Reporte de verificación del sistema mostrando Ubuntu 22.04 LTS y ROS 2 Humble operativo.](figuras/terminal_diagnostico_ros2.png)  
*Figura 10: Reporte de verificación del sistema mostrando Ubuntu 22.04 LTS y ROS 2 Humble operativo.*
