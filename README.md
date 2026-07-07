# HAPS — Estación Terrena: Recepción y Decodificación LoRa (STM32WL55)
### Nodo receptor de telemetría para HAPS (High Altitude Platform System)

![Plataforma](https://img.shields.io/badge/MCU-STM32WL55-03234B?logo=stmicroelectronics&logoColor=white)
![Radio](https://img.shields.io/badge/Radio-LoRa%20915%2F917.3MHz-2E8B57)
![IDE](https://img.shields.io/badge/IDE-STM32CubeIDE-blue)
![Estado](https://img.shields.io/badge/Estado-En%20desarrollo-yellow)

Firmware de la **estación terrena (nodo receptor)** del proyecto HAPS, desarrollado en **CEGA Electrónica**. Este nodo escucha el enlace LoRa punto a punto, recibe los paquetes binarios enviados por el [nodo de vuelo (`lora_tx_sensores`)](https://github.com/francojsantander22-afk/lora_tx_sensores), **decodifica el protocolo TLV** y vuelca en consola los valores físicos de cada sensor en tiempo real, respondiendo además con un acuse de recibo (ACK) al transmisor.

> 📡 Este repositorio es la **contraparte receptora** de [`lora_tx_sensores`](https://github.com/francojsantander22-afk/lora_tx_sensores), donde está documentada la arquitectura de hardware del nodo de vuelo, la red de sensores y el detalle completo del protocolo TLV.

---

## Tabla de contenidos

- [Rol dentro del sistema HAPS](#rol-dentro-del-sistema-haps)
- [Enlace LoRa (Sub-GHz)](#enlace-lora-sub-ghz)
- [Decodificación del protocolo TLV](#decodificación-del-protocolo-tlv)
- [Máquina de estados RX/ACK](#máquina-de-estados-rxack)
- [Output de consola](#output-de-consola)
- [Compilación y dependencias](#compilación-y-dependencias)
- [Estructura del repositorio](#estructura-del-repositorio)
- [Autores](#autores)

---

## Rol dentro del sistema HAPS

Durante el vuelo, el nodo de a bordo (`lora_tx_sensores`) empaqueta la telemetría (IMU, presión, humedad, temperatura, GPS, batería) en tramas binarias **TLV** y las transmite por LoRa. Este repositorio implementa el lado receptor: un microcontrolador **STM32WL55** que actúa como estación terrena, permaneciendo en escucha permanente, decodificando cada trama recibida y confirmando la recepción mediante un paquete de **ACK**, cerrando así el ciclo de comunicación *ping-pong* con el transmisor.

```
[Nodo de vuelo: sensores + TLV + TX] --LoRa 915MHz--> [Estación terrena: RX + decodificación] --ACK--> [Nodo de vuelo]
```

## Enlace LoRa (Sub-GHz)

El enlace se gestiona con el mismo middleware **SubGHz_Phy** de ST, en modo punto a punto (P2P), con los parámetros de radio simétricos a los del transmisor para garantizar la sincronización del enlace:

| Parámetro | Valor |
|---|---|
| Frecuencia | 915 MHz (config. a 917.3 MHz para evitar solapamiento) |
| Bandwidth (BW) | 125 kHz |
| Spreading Factor (SF) | 7 (reconfigurable hasta SF12) |
| Rol | Receptor (esclavo) — responde con ACK ante cada paquete válido |

## Decodificación del protocolo TLV

Cada trama recibida se recorre byte a byte identificando el **Tag** (tipo), la **Length** (longitud) y el **Value** (dato en *Big-Endian*), reconstruyendo únicamente las variables que el nodo de vuelo decidió incluir en ese ciclo (si no hubo *fix* de GPS, por ejemplo, esos campos simplemente no están presentes en la trama).

| Tag | Variable decodificada | Longitud | Formato |
|---|---|---|---|
| `0x01` | Hora UTC (GPS) | 3 bytes | Horas, Minutos, Segundos |
| `0x02` | Coordenadas GPS | 8 bytes | Latitud y Longitud (`int32_t`) |
| `0x03` | Altitud GPS | 2 bytes | Metros sobre el nivel del mar |
| `0x04` | Velocidad de desplazamiento | 2 bytes | km/h × 100 |
| `0x05` | Aceleración (IMU) | 6 bytes | Ejes X, Y, Z (`int16_t`) |
| `0x06` | Giroscopio (IMU) | 6 bytes | Ejes X, Y, Z (`int16_t`) |
| `0x07` | Temperatura SHT20 | 2 bytes | °C × 100 |
| `0x08` | Humedad SHT20 | 2 bytes | % × 100 |
| `0x09` | Presión atmosférica (MS5611) | 4 bytes | mbar × 100 (`uint32_t`) |
| `0x0B` | Voltaje de batería | 2 bytes | mV (`uint16_t`) |
| `0x0C` | Estado de carga (SoC) | 1 byte | % (0–100) |
| `0x0D` | Azimut (magnetómetro) | 2 bytes | Grados × 100 |
| `0x0E` | Temperatura de batería (DS18B20) | 2 bytes | °C × 100 |
| `0x0F` | Estado del calefactor (*heater*) | 1 byte | Booleano |

Los valores escalados (×100) se reconvierten a punto flotante antes de imprimirse por consola, de forma que cada variable se muestre en sus unidades físicas reales.

## Máquina de estados RX/ACK

Al igual que en el transmisor, la radio se controla mediante una FSM no bloqueante corrida sobre el secuenciador `UTIL_SEQ`:

1. El nodo permanece en estado **RX**, a la espera de una trama entrante.
2. Al recibir un paquete (`OnRxDone`), se valida su integridad y se ejecuta la decodificación TLV campo por campo.
3. Los valores decodificados se imprimen por consola de depuración.
4. Se transmite un **ACK** de vuelta al nodo emisor, confirmando la recepción exitosa del paquete.
5. El sistema retorna al estado RX para esperar la siguiente trama del ciclo de telemetría.

---

## Output de consola

Cada trama recibida se decodifica en tiempo real y se vuelca por consola mostrando todas las variables físicas recuperadas del paquete TLV (posición, orientación, condiciones ambientales y estado de energía del nodo de vuelo):

<p align="center">
  <img src="images/output_decodificacion.jpeg" alt="Output de consola con datos decodificados" width="700">
  <br>
  <em>Datos decodificados en consola a partir del paquete TLV recibido</em>
</p>

---

## Compilación y dependencias

- **IDE:** STM32CubeIDE
- **Paquete MCU:** STM32Cube MCU Package para la serie STM32WL
- **Middleware:** `SubGHz_Phy` (STMicroelectronics)

```bash
git clone https://github.com/francojsantander22-afk/lora_rx_deco.git
```
Abrir el proyecto en STM32CubeIDE (`.project` / `.cproject`) y compilar normalmente. El archivo `LoRa_RX.ioc` contiene la configuración de periféricos generada por CubeMX.

## Estructura del repositorio

```
lora_rx_deco/
├── Core/                          # Código de aplicación (main.c, decodificación TLV)
├── Drivers/                       # HAL/CMSIS de STM32
├── Middlewares/Third_Party/SubGHz_Phy/
├── SubGHz_Phy/                    # App de radio y FSM RX/ACK
├── Utilities/                     # Secuenciador UTIL_SEQ y utilidades de ST
├── LoRa_RX.ioc                    # Configuración CubeMX
├── STM32WLE5CCUX_FLASH.ld         # Linker script
└── images/                        # Capturas usadas en este README
```

---

## Autores

**Franco Santander** · **Lisandro Elmelaj** — CEGA Electrónica, proyecto HAPS (High Altitude Platform System)

> 📎 Nota: agregar la captura del output de consola (`output_decodificacion.png`) dentro de una carpeta `images/` en la raíz del repo.
