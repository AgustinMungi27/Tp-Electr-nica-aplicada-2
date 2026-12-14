# Tacómetro óptico con sensor TCRT5000

> Mide la velocidad de giro de un eje sin contacto y muestra las revoluciones por minuto en una PC. En tres ensayos frente al tacómetro VA8030, el error relativo absoluto medio fue del **0,31 %**.

<p align="center">
  <img src="./fotos/prototipo.jpg" width="660" alt="Prototipo en el banco de pruebas con la placa de acondicionamiento, la Blue Pill y el osciloscopio Rigol">
</p>

**Trabajo Final Integrador · Electrónica Aplicada II** · Integración con Técnicas Digitales II<br>
Ingeniería Electrónica · UTN Facultad Regional Córdoba · Cohorte 2026

## Integrantes

| Nombre | GitHub |
| --- | --- |
| Pedro Agustín Mungi | [@AgustinMungi27](https://github.com/AgustinMungi27)   |
| Tomás Aguirre | [@TomasAguirre37](https://github.com/TomasAguirre37) |
| Agustín Coronel | Sin cuenta |

## Descripción

Cada vez que una marca reflectante pasa frente al TCRT5000, cambia la corriente de su fototransistor. El circuito convierte esa variación en un pulso digital. La **STM32F103C8T6 (Blue Pill)** mide el tiempo entre flancos ascendentes y envía la velocidad a la PC por USB CDC.

Para **N** marcas equidistantes por vuelta y un período **T** en segundos entre pulsos, la velocidad es **n = 60 / (N · T)**. Con una marca y un pulso cada 20 ms, el eje gira a **3000 rpm**.

![Diagrama del diseño optimizado. El TCRT5000 entrega una corriente que se convierte en tensión, se filtra y se transforma en pulsos de 3,3 V.](./fotos/bloques.png)

## Especificaciones

| Parámetro | Valor de diseño | Valor medido |
| --- | --- | --- |
| Velocidad de giro | 300 a 12 000 rpm en simulación | 3378, 3933 y 4084 rpm en la Blue Pill |
| Marcas por vuelta | 1 a 255 configurables | 1 en los tres ensayos |
| Salida digital | 0 a 3,3 V | Nivel bajo cercano a 0 V y pico de 3,44 V |

## Diseño

- **Conversión de corriente a tensión.** Un LM358 funciona como amplificador de transimpedancia. En el diseño optimizado, una fotocorriente de 1 mA produce una variación de 1,5 V en la resistencia de realimentación de 1,5 kΩ. La salida pasa de 1,79 V a 3,29 V.
- **Filtrado.** El filtro pasaaltos de 1,59 Hz atenúa la componente continua de la luz ambiente. El filtro pasabajos de 1,59 kHz reduce el ruido de alta frecuencia. Los seguidores aíslan las redes RC.
- **Salida lógica.** La histéresis del comparador Schmitt reduce los disparos por ruido. El BC548B y una resistencia de 10 kΩ a 3,3 V adaptan la señal a la entrada de la Blue Pill.

## Simulación

La [sección 15 del informe](./informe/Informe_Tacometro_TCRT5000.pdf#page=17) muestra el barrido en LTspice de **5 a 200 Hz** con una marca por vuelta. A 3000 rpm, el período simulado fue de 20 ms aun con 30 µA de corriente de fondo y una interferencia de 15 µA a 10 kHz.

El [esquema de LTspice](./simulaciones/Tacometro_Optico_TCRT5000_C.asc) conserva una configuración distinta de la placa ensayada y del diseño optimizado. La referencia ideal se calcula con **VREF = V1 × R1 / (R1 + R2)**, donde R1 = 10 kΩ.

| Configuración | Fuente | R2 | R3 | R6 | C4 | R9 | VREF ideal |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Prototipo de KiCad | 5 V | 10 kΩ | 220 Ω | 10 kΩ | 220 pF | 1 MΩ | 2,50 V |
| Archivo `.asc` | 4,37 V | 18 kΩ | 220 Ω | 10 kΩ | 220 pF | 820 kΩ | 1,56 V |
| Diseño optimizado | 5 V | 18 kΩ | 390 Ω | 1,5 kΩ | 1,5 nF | 1 MΩ | 1,79 V |

[Circuito optimizado](./fotos/ltspice.jpg) · [Transitorio](./fotos/transitorio.jpg) · [Bode](./fotos/bode.jpg) · [Ensayo con ruido](./fotos/ruido.jpg) · [Barrido](./fotos/barrido.jpg) · [Detalle a 12 000 rpm](./fotos/12000-rpm.jpg)

<details>
<summary>Cómo reproducir los ensayos en LTspice</summary>

Abrir `Tacometro_Optico_TCRT5000_C.asc` en la carpeta [simulaciones/](./simulaciones/). Mantener [LM358.lib](./simulaciones/LM358.lib), [BC548B.lib](./simulaciones/BC548B.lib) y [TCRT5000.lib](./simulaciones/TCRT5000.lib) en el mismo directorio. Para reproducir las figuras del informe, usar una copia del esquema y ajustar **V1, R3, R6, C4 y R9** según la última fila de la tabla.

- Para el transitorio nominal, mantener `RPM=3000`, `N_MARKS=1`, `DUTY=0.2` y `.tran 0 0.6 0 10u`. Observar `V(out_digital)` entre 400 y 500 ms.
- Para el barrido de velocidad, activar `.step param RPM list 300 600 1500 3000 6000 12000` junto con el transitorio.
- Para el ensayo con ruido a 3000 rpm, desactivar el barrido y fijar `I_AMB=30u`, `I_NOISE=15u` y `F_NOISE=10k`.
- Para el diagrama de Bode, volver a la condición sin perturbaciones, desactivar `.tran` y `.step`, y activar `.ac dec 100 0.1 1Meg`. Graficar `V(v_buf2)/V(v_tia)` para evaluar el filtrado.

</details>

## Implementación y mediciones

La [placa de acondicionamiento](./hardware/Circuito_LM358.kicad_pro) utiliza tres LM358 de montaje pasante. El osciloscopio Rigol DS1052E registró un máximo de **3,44 V** y una frecuencia de **4,808 Hz** en una prueba de pulsos independiente de los tres ensayos con motor.

Los archivos editables de KiCad están en [hardware/](./hardware/). Se puede consultar el [esquemático](./hardware/Circuito_LM358.kicad_sch) y el [diseño de la PCB](./hardware/Circuito_LM358.kicad_pcb).

[Imagen del esquema](./fotos/esquema.jpg) · [Imagen de la PCB](./fotos/pcb.jpg) · [Oscilograma](./fotos/osciloscopio.jpg)

La Blue Pill recibe los pulsos en **PA0**. El [firmware con FreeRTOS](./firmware/src/main.c) calcula las rpm y las envía por [USB CDC](./firmware/src/usb_cdc.c) a la [interfaz de Python](./firmware/pc/tacometro_pc.py).

Con una marca reflectante en el eje, se comparó la lectura de la Blue Pill con la del PROTOMAX [VA8030](./fotos/va8030.jpg). El error relativo se calculó como **100 × (Blue Pill − VA8030) / VA8030**.

| Ensayo | Blue Pill (rpm) | VA8030 (rpm) | Diferencia (rpm) | Error relativo |
| --- | ---: | ---: | ---: | ---: |
| 1 | [3378](./fotos/ensayo-1-pc.jpg) | [3381](./fotos/ensayo-1-patron.jpg) | −3 | −0,09 % |
| 2 | [3933](./fotos/ensayo-2-pc.jpg) | [3958](./fotos/ensayo-2-patron.jpg) | −25 | −0,63 % |
| 3 | [4084](./fotos/ensayo-3-pc.jpg) | [4092](./fotos/ensayo-3-patron.jpg) | −8 | −0,20 % |

La mayor diferencia fue de **25 rpm (0,63 %)** en el segundo ensayo. El error relativo absoluto medio del **0,31 %** corresponde a estas tres velocidades. El intervalo completo de 300 a 12 000 rpm se estudió en simulación.

<details>
<summary>Conexión, lectura y calibración</summary>

1. Programar la Blue Pill con ST-Link y el archivo [app.hex](./firmware/app.hex). Para recompilar, ejecutar `make` desde [firmware/](./firmware/) con `arm-none-eabi-gcc` instalado. La [guía del firmware](./firmware/README.md) detalla la compilación y la programación.
2. Conectar la alimentación de 5 V en J1, los 3,3 V del *pull-up* en J2 y el TCRT5000 en J3. Unir las masas según la [guía de conexiones](./firmware/CONEXIONES.txt). La señal `SALIDA` se toma del colector de Q1 y se conecta a **PA0**. J2 solo lleva 3,3 V y masa.
3. Conectar la Blue Pill a la PC con un cable micro-USB de datos. En Windows, con Python 3 instalado, ejecutar [INICIAR_TACOMETRO.bat](./firmware/pc/INICIAR_TACOMETRO.bat) en `firmware/pc/`. El programa instala `pyserial` y abre la interfaz. Seleccionar la cantidad de marcas por vuelta y pulsar **Guardar**.
4. Seleccionar **LIVE** para ver la lectura. **HOLD** congela el valor y **MAX** y **MIN** muestran los extremos. Es posible alternar entre rpm y rps.
5. Para calibrar, mantener estable la velocidad, ingresar la lectura del VA8030 y pulsar **Calibrar**. El firmware calcula **K = rpm de referencia / rpm sin corregir** y guarda el factor en memoria Flash. En el primer ensayo, el cociente 3381 / 3378 da **K ≈ 1,0009**.

En la Blue Pill, **EXTI0** detecta los flancos ascendentes y **TIM2** proporciona la base de tiempo de 1 µs. Una tarea de FreeRTOS actualiza la medición cada 50 ms y otra envía la lectura por USB cada 200 ms. El intervalo nominal del firmware es de 100 a 30 000 rpm. La calibración corrige la escala de velocidad, pero no recupera pulsos perdidos.

</details>

## Demo

En el primer ensayo, la aplicación mostró **3378 rpm** y el VA8030 indicó **3381 rpm**. Las lecturas de la tabla enlazan a las fotos de los tres ensayos.



https://github.com/user-attachments/assets/7eeb4236-ab5c-450e-af42-859f9eb02b09



https://github.com/user-attachments/assets/0562edb6-7e46-4e27-a8e8-bfa79f0e5164



| Prototipo e interfaz USB | Tacómetro de referencia |
|:---:|:---:|
| [<img src="./fotos/ensayo-1-pc.jpg" width="240" alt="Aplicación de la Blue Pill con una lectura de 3378 rpm">](./fotos/ensayo-1-pc.jpg) | [<img src="./fotos/ensayo-1-patron.jpg" width="240" alt="VA8030 con una lectura de 3381 rpm">](./fotos/ensayo-1-patron.jpg) |

## Informe técnico

[Informe final (PDF)](./informe/Informe_Tacometro_TCRT5000.pdf) · [Hoja de datos del LM358](./informe/datasheets/LM358P.pdf) · [Hoja de datos del TCRT5000](./informe/datasheets/TCRT5000.pdf) · [Manual del VA8030](./informe/VA8030.pdf)

## Estructura del repositorio

```text
simulaciones/   Esquema de LTspice y modelos del sensor, LM358 y BC548B
hardware/       Proyecto de KiCad, esquemático y placa de circuito impreso
firmware/       Código de la Blue Pill, FreeRTOS, CMSIS, binarios e interfaz de PC
informe/        Informe final, hojas de datos y manual del tacómetro VA8030
fotos/          Prototipo, diagramas, simulaciones y mediciones de laboratorio
```
