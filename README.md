# TP2 — Periféricos base: ADC, PWM, Temporizadores e Interrupciones Externas

**Sistemas Embebidos — Ingeniería Electrónica**
**Integrantes:**
- Maximo Mariani — LU 1151848
- Santiago Bolanca — LU 1176307

**Docente:** Dr. Ing. Leonardo J. Amet
**Plataforma:** STM32F103C8T6 Blue Pill
**Toolchain:** `arm-none-eabi-gcc` + libopencm3

## Resumen

Este TP implementa un sistema embebido bare-metal sobre Blue Pill que integra
ADC, PWM por hardware, temporizadores e interrupciones externas bajo una
arquitectura event-driven.

- **ADC1 CH0 (PA0):** muestrea un potenciómetro de 10 kΩ.
- **TIM3:** genera una interrupción cada 50 ms para la base temporal del
  sistema y el anti-rebote del pulsador.
- **TIM2 CH2 (PA1):** genera PWM por hardware a 1 kHz para controlar el brillo
  de un LED externo.
- **EXTI1 (PB1):** detecta el pulsador y permite ciclar tres modos de mapeo
  ADC → duty cycle: `DIRECTO`, `INVERSO` y `FIJO_50`.
- **USART1 TX (PA9):** imprime lecturas y estado a 115200 8N1.

## Estructura actual

La entrega está organizada así:

```text
BLUEPILL/
├── bluepill-libopencm3/
│   ├── common/
│   │   └── linker.ld
│   └── libopencm3/
└── tp2-embebidos-mariani/
    ├── README.md
    ├── .gitignore
    ├── bin/
    │   ├── firmware.bin
    │   ├── firmware.elf
    │   ├── firmware.hex
    │   ├── firmware.map
    │   ├── main.d
    │   └── main.o
    ├── evidencia/
    │   ├── build/
    │   │   └── build_completo.log
    │   ├── capturas/
    │   │   ├── Lecturas_Consola.png
    │   │   ├── Modos_Consola.png
    │   │   ├── Led_10%.JPEG
    │   │   ├── Led_50%.JPEG
    │   │   └── Led_100%.JPEG
    │   └── conexionado/
    │       └── Conexionado.JPEG
    ├── informe/
    └── proyecto/
        ├── Makefile
        └── src/
            └── main.c
```

Notas:

- `proyecto/` contiene el código fuente y el `Makefile`.
- `bin/` contiene artefactos generados por la compilación.
- `evidencia/build/` contiene el log completo de compilación.
- `evidencia/capturas/` contiene capturas de consola y fotos del LED.
- `evidencia/conexionado/` contiene la foto del armado.
- `informe/` está reservado para el informe, pero actualmente no contiene
  archivos.

## Prerrequisitos

- `arm-none-eabi-gcc`, `arm-none-eabi-objcopy`, `arm-none-eabi-size` y `make`
  disponibles en el `PATH`.
- `bluepill-libopencm3` ubicado como carpeta hermana de
  `tp2-embebidos-mariani`, es decir:

```text
~/BLUEPILL/bluepill-libopencm3/
~/BLUEPILL/tp2-embebidos-mariani/
```

- OpenOCD disponible en `/usr/bin/openocd`.
- ST-Link V2 conectado a la Blue Pill por SWD.
- Adaptador USB-Serial conectado a `PA9` y `GND`.
- En WSL2, los dispositivos USB deben estar adjuntos con `usbipd`.

## Compilación

Desde la carpeta del proyecto:

```bash
cd ~/BLUEPILL/tp2-embebidos-mariani/proyecto
make clean
make
```

El `Makefile` genera los artefactos en `../bin/`:

- `firmware.elf`
- `firmware.bin`
- `firmware.hex`
- `firmware.map`
- `main.o`
- `main.d`

Para guardar la salida completa del build dentro de la carpeta de evidencia:

```bash
cd ~/BLUEPILL/tp2-embebidos-mariani/proyecto
mkdir -p ../evidencia/build
make 2>&1 | tee ../evidencia/build/build_completo.log
```

Salida registrada actualmente:

```text
   text    data     bss     dec     hex filename
   8217      92      24    8333    208d ../bin/firmware.elf
```

## Flash

El `Makefile` usa OpenOCD con ST-Link y define el `CPUTAPID` para la placa:

```make
CPUTAPID = 0x2ba01477
```

Para programar la Blue Pill:

```bash
cd ~/BLUEPILL/tp2-embebidos-mariani/proyecto
sudo make flash
```

En WSL2, antes de flashear hay que adjuntar el ST-Link desde PowerShell
administrador:

```powershell
usbipd list
usbipd attach --wsl --busid <BUSID>
```

## Monitor serie

Conectar el adaptador USB-Serial:

| Adaptador USB-Serial | Blue Pill |
|---|---|
| RX | PA9 |
| GND | GND |

Luego abrir la consola:

```bash
picocom -b 115200 /dev/ttyUSB0
```

Para salir de `picocom`: `Ctrl+A` y luego `Ctrl+X`.

## Conexionado

| Pin Blue Pill | Conecta a | Función |
|---|---|---|
| `PA0` | Centro del potenciómetro 10 kΩ | ADC1 IN0 |
| `PA1` | Resistencia 220 Ω → ánodo LED | TIM2 CH2 PWM |
| `PA9` | RX del adaptador USB-Serial | USART1 TX |
| `PB1` | Pulsador a 3.3 V + resistencia 10 kΩ pull-down a GND | EXTI1 |
| `3.3V` | Extremo positivo del potenciómetro y pulsador | Alimentación |
| `GND` | Potenciómetro, cátodo LED, pull-down y USB-Serial | Referencia común |

La evidencia del conexionado está en:

```text
evidencia/conexionado/Conexionado.JPEG
```

## Verificación funcional

Al iniciar, la UART imprime:

```text
=== TP2 - VERSION FINAL ===
Pote: brillo del LED segun modo.
Boton: cicla DIRECTO -> INVERSO -> FIJO_50.
```

Luego informa el modo activo, el valor ADC, la tensión estimada y el duty cycle:

```text
>>> MODO: DIRECTO <<<
[DIRECTO] ADC=2048 (1650 mV)  duty= 50 %
```

Pruebas esperadas:

- Al girar el potenciómetro, el brillo del LED varía de forma continua.
- En modo `DIRECTO`, mayor ADC implica mayor duty.
- En modo `INVERSO`, mayor ADC implica menor duty.
- En modo `FIJO_50`, el duty queda fijo en 50 %.
- Al presionar el pulsador en `PB1`, el sistema cicla:
  `DIRECTO → INVERSO → FIJO_50 → DIRECTO`.
- La consola reporta una muestra cada 50 ms, equivalente a 20 muestras/s.

## Evidencia incluida

```text
evidencia/
├── build/
│   └── build_completo.log
├── capturas/
│   ├── Lecturas_Consola.png
│   ├── Modos_Consola.png
│   ├── Led_10%.JPEG
│   ├── Led_50%.JPEG
│   └── Led_100%.JPEG
└── conexionado/
    └── Conexionado.JPEG
```

## Targets útiles del Makefile

| Comando | Descripción |
|---|---|
| `make` | Compila `firmware.elf`, `firmware.bin`, `firmware.hex` y muestra `size`. |
| `make clean` | Borra `../bin/`. |
| `make flash` | Programa la placa usando OpenOCD y ST-Link. |
| `make size` | Muestra uso de Flash/SRAM. |
| `make disasm` | Muestra el desensamblado del ELF. |
| `make inspect` | Muestra headers y secciones del ELF. |
| `make symbols` | Lista los primeros símbolos definidos. |
| `make openocd` | Inicia OpenOCD para debug. |
| `make gdb` | Conecta `gdb-multiarch` a OpenOCD. |
| `make libopencm3` | Fuerza rebuild de libopencm3 para STM32F1. |

## Entorno utilizado

- WSL2 Ubuntu sobre Windows
- VSCode
- `usbipd-win` para adjuntar ST-Link y USB-Serial a WSL2
- `picocom` como monitor serie
- OpenOCD + ST-Link para programación
