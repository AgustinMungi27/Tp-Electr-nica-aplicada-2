# Tacometro optico TCRT5000 + Blue Pill + FreeRTOS + USB

## Cambio principal de esta version

Esta version **NO usa UART/USART** y no necesita FTDI, CP2102 ni ningun adaptador USB-UART.

La comunicacion entre la PC y la STM32F103C8T6 se realiza directamente por el conector **micro-USB de la Blue Pill** usando el periferico USB Full-Speed del STM32:

- **PA11 = USB D-**
- **PA12 = USB D+**
- El cable micro-USB conecta directamente Blue Pill <-> PC.
- Windows puede mostrar el dispositivo como un puerto COM porque el firmware implementa **USB CDC ACM (Virtual COM)**. Esto es solo la interfaz del driver de Windows: **el hardware USART de la STM32 no se utiliza**.

El firmware usa VID/PID de desarrollo `CAFE:4001` y se identifica como `BluePill RTOS Tachometer`.

## Conexion del tacometro

La salida del circuito LTspice se conecta asi:

```text
TCRT5000 + acondicionamiento
          |
          +---- OUT_DIGITAL (0 a 3.3 V) ----> PA0 Blue Pill
          |
         GND -------------------------------> GND Blue Pill

Blue Pill micro-USB ------------------------> USB PC
```

No conectar `OUT_DIGITAL` a PA11/PA12. Esos dos pines pertenecen al USB.

## Funciones implementadas

El firmware reproduce las funciones relevantes del tacometro de referencia:

- Medicion LIVE.
- HOLD.
- MAX.
- MIN.
- RPM / RPS.
- Numero de marcas/alabes por vuelta.
- Reinicio de MAX/MIN.
- Calibracion contra un tacometro patron.
- Guardado de calibracion, unidad, modo de entrada PA0 y marcas por vuelta en Flash.
- Seleccion en vivo del modo de entrada `PA0` (`PULL-DOWN`, `FLOTANTE` o `PULL-UP`) con el boton `Cambiar modo PA0` (comando `P`).
- Diagnostico en vivo de `PA0` (voltaje en mV via ADC1, nivel digital, flancos crudos/rechazados y pulsos validos) con el boton `Estado / PA0` (comando `S`).

La medicion interna se actualiza cada 50 ms (20 Hz) y la interfaz de PC se refresca cada 200 ms (5 Hz), sin auto-apagado.

## Calibracion

1. Hacer girar el eje y mantener una velocidad estable.
2. Leer simultaneamente el tacometro patron.
3. En el programa de PC escribir la RPM indicada por el patron.
4. Pulsar `Calibrar`.
5. La Blue Pill calcula:

```text
factor = RPM_patron / RPM_sin_corregir
RPM_corregida = RPM_medida * factor
```

6. El factor queda guardado en Flash y se conserva al apagar la placa.

## Programa de PC

Carpeta `pc/`:

- `tacometro_pc.py`: interfaz grafica.
- `requirements.txt`: requiere `pyserial`.
- `INICIAR_TACOMETRO.bat`: instala pyserial si hace falta y abre el programa.

En Windows:

1. Conectar la Blue Pill por micro-USB.
2. Esperar a que Windows enumere `BluePill RTOS Tachometer`.
3. Ejecutar `pc/INICIAR_TACOMETRO.bat`.
4. El programa busca automaticamente VID `CAFE`, PID `4001`.

Aunque Windows le asigne un nombre `COMx`, ese puerto es **USB CDC**, no UART fisico. PA9 y PA10 quedan libres.

## Tareas FreeRTOS

### Tarea RPM - prioridad 4

Lee de forma atomica cada 50 ms los pulsos acumulados por `EXTI0` (con base de tiempo `TIM2` a 1 MHz / 1 us), filtra rebotes y actualiza rapidamente tanto aceleraciones como desaceleraciones/paradas.

### Tarea MenuUSB - prioridad 2

Gestiona los comandos recibidos desde la PC por USB CDC, muestra LIVE/HOLD/MAX/MIN cada 200 ms usando buffer de linea completo, realiza la calibracion y permite cambiar el modo de `PA0` o leer su diagnostico.

### Interrupcion EXTI0 y base de tiempo TIM2

`EXTI0_IRQHandler()` detecta cada flanco ascendente de `OUT_DIGITAL` en `PA0` y mide el periodo con `TIM2` corriendo a 1 MHz (resolucion de 1 us, compatible con STM32F103 originales y clones).

### Interrupcion USB

`USB_LP_CAN1_RX0_IRQHandler()` atiende enumeracion USB y transferencia CDC. Los bytes recibidos de la PC se pasan a la tarea de menu mediante una Queue de FreeRTOS.

## Compilar

Requiere `arm-none-eabi-gcc`:

```bash
make clean
make
```

Genera:

- `app.elf`
- `app.bin`
- `app.hex`

## Grabar por ST-Link

Para Blue Pill clon:

```bash
make flash
```

Si usas una version antigua de OpenOCD que requiera `hla_swd`, ejecuta:

```bash
make flash OPENOCD_TRANSPORT=hla_swd
```

Tambien estan disponibles:

```bash
make flash-cs32
make flash-original
```

El ST-Link solo se usa para **grabar/debuggear**. Una vez grabado el firmware, la comunicacion normal con la aplicacion de PC se hace exclusivamente por el micro-USB de la Blue Pill.

## Nota importante sobre algunas Blue Pill clon

Algunas placas clon llevan un valor incorrecto en la resistencia pull-up de USB D+. Si la PC no detecta absolutamente ningun dispositivo aunque el firmware este correctamente grabado, revisar la resistencia de pull-up de D+ de la placa. En una Blue Pill correcta, el USB FS utiliza una pull-up aproximada de 1.5 kohm hacia 3.3 V en D+.

## Pines usados

| Funcion | Pin |
|---|---|
| Entrada tacometro `OUT_DIGITAL` | PA0 |
| USB D- | PA11 |
| USB D+ | PA12 |
| SWDIO para programacion | PA13 |
| SWCLK para programacion | PA14 |
| USART1 PA9/PA10 | **No utilizado** |
