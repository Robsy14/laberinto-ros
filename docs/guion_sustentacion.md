# Guion de sustentación — Plataforma robótica de laberinto

**Duración objetivo:** ~14 minutos (con la Etapa 7: ~15 minutos; si vamos cortos de tiempo, hablamos un poco más rápido)
**Integrantes:** Lina Robsana Jamioy Tisoy y Tomás Rocha Castaño
**Empieza:** Lina · **Cierra:** Tomás

> Cómo usar este guion: cada bloque dice **quién habla**, el **tiempo aprox.** y
> **qué mostrar** (imagen o video). El texto está escrito para leerse/decirse
> con naturalidad. Las palabras técnicas van explicadas la primera vez que
> aparecen. No hace falta leerlo literal: es una guía.

---

## 0. Introducción — LINA (≈1.8 min)
**Mostrar:** portada del informe / una imagen del laberinto.

"Buenos días. Somos Lina y Tomás, y les vamos a presentar nuestro proyecto:
una plataforma robótica que resuelve un laberinto de forma autónoma.

La idea es fácil de imaginar: todos hemos jugado alguna vez con esos juguetes
en los que hay que llevar una bolita hasta la salida de un laberinto inclinando
una tablita con las manos. Pues nuestro proyecto es exactamente eso, pero en
lugar de moverlo una persona, lo mueve un robot: una plataforma que se inclina
sola para llevar la esfera desde la entrada hasta la salida, sin que nadie la
toque.

Para lograrlo, el sistema tiene que hacer lo mismo que haría una persona:
**ver** dónde está la bola, **pensar** un camino hasta la salida, **decidir**
cómo inclinar la plataforma y **mover** la plataforma. A esas cuatro partes las
llamamos percepción, planificación, control y actuación.

Todo esto lo montamos sobre dos herramientas principales. La primera es
**ROS 2**, que es el estándar en robótica para que varios programas se
comuniquen entre sí: en vez de un programa gigante, tenemos piezas pequeñas que
se pasan información. Y la segunda es **Gazebo**, que es un simulador: nos
permite probar la física —la gravedad, los choques, la fricción— sin tener que
construir nada físico.

Lo más importante de cómo trabajamos fue que lo hicimos **por etapas**, una
sobre la otra. Así, cuando algo fallaba, sabíamos exactamente en qué parte
buscar. Les vamos a contar ese recorrido etapa por etapa. Tomás empieza con la
primera."

---

## 1. Etapa 0 — La lógica probada en 2D — TOMÁS (≈2.0 min)
**Mostrar:** `capturas/etapa0_24_ejemplo_laberinto.png` y el **video de la búsqueda A\* vs Dijkstra** (youtu.be/7-FfGgri9zU).

"Gracias, Lina. Antes de meternos con un mundo en 3D, que es más complicado,
hicimos una primera versión muy sencilla en Python, en dos dimensiones. El
laberinto es una cuadrícula, y aquí probamos que la **lógica** funcionara antes
de complicarnos.

La pieza clave de esta etapa es el planificador, que es el que encuentra el
camino. Nosotros usamos un algoritmo que se llama **A estrella** (A\*). Y aquí
viene una decisión que queremos justificar: ¿por qué A\* y no otro?

Lo comparamos con otro algoritmo clásico, **Dijkstra**. Los dos encuentran el
camino más corto, eso es igual. La diferencia es cómo buscan. Dijkstra explora
en todas las direcciones por igual, como una mancha que crece. A\* es más
listo: usa una **pista** —una estimación de hacia dónde está la salida— para
explorar primero por donde tiene sentido. 

En este video se ve la diferencia: Dijkstra pinta casi todo el laberinto
buscando, mientras que A\* va mucho más directo. En números: en nuestro
laberinto, A\* revisó 12 casillas y Dijkstra 27, para llegar al mismo
resultado. En laberintos más abiertos la diferencia es aún mayor. Por eso
elegimos A\*: mismo camino, mucho menos trabajo.

También modelamos cómo rueda la bola y le pusimos un **controlador PD**, que es
el que decide cuánto inclinar. 'PD' significa proporcional-derivativo: mira el
error, qué tan lejos está la bola del objetivo, y qué tan rápido se mueve, y con
eso calcula la inclinación. Elegimos PD porque es simple y suficiente para este
problema; algo más complejo habría sido sobre-ingeniería."

---

## 2. Etapa 1 — El mundo 3D en Gazebo — LINA (≈1.3 min)
**Mostrar:** `capturas/etapa1/etapa1_01_modelo_cargado.png` y el **video de la esfera rodando** (youtu.be/2V0WlmWIvr4).

"Con la lógica ya funcionando, el siguiente paso fue llevar el laberinto a un
mundo tridimensional con física real, en Gazebo.

Aquí construimos tres cosas: la plataforma, que se inclina en dos ejes, como si
tuviera dos bisagras perpendiculares; el laberinto de 7 por 7 celdas; y la
esfera. Todo esto lo describimos con un formato estándar que se llama **URDF**,
que es básicamente un archivo que le dice al simulador cómo es el robot: sus
piezas, sus medidas y cómo se mueven.

Lo que comprobamos en esta etapa es que la física se comportara bien: que la
plataforma gire solo dentro de su límite, y que la esfera caiga, ruede y choque
con las paredes sin atravesarlas, como se ve en el video.

¿Por qué hicimos este paso por separado, sin añadir todavía el control? Porque
así nos aseguramos de que la **física** estaba bien antes de pedirle al sistema
que además guiara la bola. Si algo rodaba raro, sabíamos que era la física y no
el control. Tomás sigue con los ojos del sistema."

---

## 3. Etapa 2 — La percepción (los ojos) — TOMÁS (≈1.9 min)
**Mostrar:** `capturas/etapa2/etapa2_gz_deteccion_3_3.png` y el **video de la detección** (youtu.be/GbjX9BG_6X0).

"Esta etapa le da ojos al sistema. Le pusimos una cámara mirando el tablero
desde arriba, y con una librería de visión por computador que se llama
**OpenCV**, el sistema calcula dónde está la bola.

Esto lo hacemos con dos piezas que se complementan. La primera son los
**marcadores ArUco**, que son esos cuadritos en blanco y negro de las esquinas
—funcionan como códigos QR sencillos—. Sirven para saber dónde está el tablero
en la imagen. ¿Por qué los necesitamos? Porque la cámara es fija, pero el
tablero se inclina, entonces lo que ve la cámara se deforma. Como sabemos dónde
están las esquinas de esos marcadores en cada momento, corregimos esa
deformación cuadro a cuadro.

La segunda pieza es detectar la bola **por color**: la bola es el único objeto
rojo de la escena, así que buscamos el rojo y ahí está. Usamos color porque es
simple, rápido y muy fiable.

En el video se ve funcionando en vivo: a la izquierda Gazebo, a la derecha lo
que ve la cámara ya procesado; los marcadores detectados en azul y la bola en
verde. Al inclinar la plataforma la bola se mueve y el sistema la sigue
detectando.

Y lo mejor es que lo medimos: comparamos nuestra estimación con la posición
real que nos da el simulador, y el error fue de **1,7 milímetros** de media.
Para que se hagan una idea, una celda del laberinto mide 40 milímetros. O sea,
el sistema ve la bola con muchísima precisión. Lina sigue."

---

## 4. Etapa 3 — El planificador en ROS 2 — LINA (≈1.4 min)
**Mostrar:** `capturas/etapa3/etapa3_03_rviz.png` (mapa + ruta en RViz).

"En la etapa 3 tomamos ese algoritmo A\* que ya habíamos probado en la etapa 0
y lo convertimos en un **nodo de ROS 2**. Un nodo es simplemente uno de esos
programitas de los que hablábamos al inicio, que hace una tarea y comparte su
resultado con los demás.

Este nodo calcula la ruta y la publica para que el resto del sistema la pueda
usar. En esta imagen lo vemos en **RViz**, que es una herramienta para
visualizar lo que pasa dentro de ROS: en gris están las paredes del laberinto,
y en azul la ruta que encontró A\* desde la entrada hasta la salida.

Lo interesante de esta etapa es que casi no tuvimos que escribir código nuevo:
como el algoritmo ya estaba probado, solo lo 'envolvimos' para que hablara con
ROS. De hecho, dejamos una prueba automática que compara la ruta de este nodo
con la de la etapa 0 para asegurarnos de que son idénticas. Esto muestra la
ventaja de haber trabajado por etapas: lo que validamos antes, lo reutilizamos.
Tomás explica cómo se mueve la plataforma."

---

## 5. Etapa 4 — El control — TOMÁS (≈1.4 min)
**Mostrar:** `capturas/etapa4/etapa4_01_trayectoria.png` (trayectoria vs ruta).

"La etapa 4 es el control: convertir la posición de la bola y la ruta en una
decisión concreta de cuánto inclinar cada eje. También lo hicimos como un nodo
de ROS 2, reutilizando el controlador PD de la etapa 0.

Tiene un truco importante que se llama **punto de anticipación**: en vez de
apuntar a donde está la bola justo ahora, el control apunta a un punto un poco
más adelante en el camino. ¿Por qué? Porque así, en las esquinas, la bola
empieza a girar antes de chocar con la pared. Las esquinas de 90 grados eran el
punto de riesgo —la bola se podía quedar pegada—, y este truco lo resuelve.

En esta gráfica se ve: en azul la ruta que debía seguir, y en rojo el camino
real que hizo la bola. Van casi pegadas, y en las esquinas la línea roja las
redondea suavemente, que es justo lo que queríamos. Lina sigue con la parte en
la que conectamos todo."

---

## 6. Etapa 5 — La integración — LINA (≈1.7 min)
**Mostrar:** **video del recorrido completo** (youtu.be/ZQnO870BzOs).

"Llegamos a la etapa que junta todo. Hasta ahora teníamos las piezas por
separado: los ojos, el planificador, el control. En la etapa 5 las conectamos
en un solo lanzamiento y cerramos lo que llamamos el **lazo**.

El lazo funciona así: la cámara ve la bola, la percepción calcula su posición,
el planificador da la ruta, el control decide cómo inclinar, la plataforma se
mueve, la bola rueda... y la cámara la vuelve a ver, y todo se repite. El
sistema completo lleva la bola de la entrada a la salida **él solo**, como se ve
en este video.

Algo honesto que aprendimos aquí: los valores que funcionaban en la simulación
de Python no servían tal cual en el mundo 3D. Tuvimos que ajustar varias cosas
—cómo se relacionan las inclinaciones con el movimiento, suavizar el control,
nivelar la plataforma al arrancar—. Esto es normal y de hecho el plan del
proyecto ya lo anticipaba: pasar de la teoría a la simulación realista siempre
pide ajustes. Tomás cierra con las pruebas y los resultados."

---

## 7. Etapa 6 — Pruebas a fondo — TOMÁS (≈1.3 min)
**Mostrar:** `capturas/etapa6/etapa6_resumen.png` y el **video de las pruebas** (youtu.be/6Oflwet3Vpo).

"En la etapa 6 pusimos a prueba todo el sistema. Probamos varios
recorridos distintos —distintas entradas y salidas—, repitiendo cada uno, y
medimos cuántos completaba y con cuánta precisión. Aquí no añadimos nada nuevo:
el objetivo era medir con honestidad lo que teníamos.

El resultado: el sistema completa **7 de cada 8** recorridos que probamos, y
cuando llega lo hace con pocos milímetros de error. En esta gráfica se ve: a la
izquierda cuántos recorridos completó cada caso, a la derecha la precisión, que
siempre queda por debajo de nuestro criterio de 5 milímetros.

Un hallazgo útil: al principio varios recorridos fallaban porque la bola se
quedaba pegada en una esquina. Descubrimos que era porque la inclinación máxima
era muy baja para despegarla; la subimos un poquito y la mayoría empezó a
completarse. Quedó un recorrido que a veces llega y a veces no, que dejamos
como mejora futura. Lina les cuenta la última etapa."

---

## 8. Etapa 7 — Un laberinto más grande (31×31) — LINA (≈1.4 min)
**Mostrar:** `capturas/etapa7/etapa7_04_recorrido_31x31.png` y el **video del 31×31** (youtu.be/0mEJNFbp4Nk).

"Con todo funcionando en el laberinto de 7 por 7, nos hicimos una pregunta:
¿esto sirve para un laberinto mucho más grande? Para responderla tomamos el
laberinto de 31 por 31 de la etapa 0, el mismo con el que comparamos A\* y
Dijkstra, y lo pasamos por todo el sistema.

La buena noticia es que casi no tuvimos que escribir código nuevo. El A\* es el
mismo, y da exactamente los mismos números que en la etapa 0. La percepción y
el control tampoco cambiaron: solo ajustamos **parámetros**, que son los
valores que dependen del tamaño del laberinto, como el tamaño de cada celda.
Lo único nuevo fue que el modelo de Gazebo ahora se **genera solo** a partir
del mismo archivo del laberinto que usa el planificador, porque dibujar a mano
casi 500 pedazos de pared no tenía sentido.

Elegimos celdas de 15 milímetros y una bola más pequeña, de 12, para que
cupiera por los pasillos, y le dimos a la cámara más resolución para que la
siguiera viendo bien. También marcamos la entrada y la salida con placas con
las letras S y G, para que se vea dónde empieza y termina.

El resultado: con la cámara, la bola llegó de S a G en **5 de 5** recorridos,
en unos 25 segundos, y la visión mantuvo el mismo error de 1,7 milímetros. Es
decir, haber construido el sistema por partes también lo hizo escalable.
Tomás cierra."

---

## 9. Cierre — TOMÁS (≈1.2 min)
**Mostrar:** una diapositiva de resumen / el repositorio de GitHub.

"Para cerrar, un resumen de lo que logramos. Construimos un robot que resuelve
un laberinto solo: ve la bola con una precisión de 1,7 milímetros, planifica el
camino de forma eficiente con A\*, lo sigue con un control estable, y completa
la gran mayoría de los recorridos. Todo integrado en ROS 2 y validado en
Gazebo. Y lo llevamos de un laberinto de 7 por 7 a uno de 31 por 31 sin
reescribir el sistema.

Y cada decisión que tomamos respondió a una razón concreta: A\* porque es
eficiente, los marcadores ArUco porque aguantan la inclinación de la
plataforma, el control PD porque es simple y suficiente, y ROS 2 porque nos
dejó construir y probar por partes.

Como trabajo futuro nos quedan tres cosas: hacerlo aún más robusto para que
todos los recorridos lleguen siempre; probar el laberinto de 31 por 31 con
otras entradas y salidas, y escalarlo a laberintos aún más grandes, donde el
reto está en la cámara; y, más adelante, llevarlo a una plataforma física real.

Y eso es todo. Muchas gracias. ¿Tienen alguna pregunta?"

---

## Anexo: posibles preguntas y respuestas cortas
- **¿Por qué simulación y no físico?** El alcance del proyecto es la simulación
  funcional; la física queda como trabajo futuro. Gazebo nos da física realista
  y además la posición real para validar la visión.
- **¿Por qué una cámara fija y no sobre la plataforma?** Una cámara fija es más
  sencilla y estable; la inclinación la compensamos con los marcadores ArUco.
- **¿Qué pasa si no ve la bola un instante?** El sistema reutiliza la última
  referencia válida unos cuadros, para no perder el control.
- **¿Qué es una homografía?** (si sale el término) Es la corrección matemática
  que relaciona lo que ve la cámara con las medidas reales del tablero cuando
  está inclinado.
- **¿El error de 1,7 mm es bueno?** Sí: una celda mide 40 mm, así que el error
  es menos del 5% de una celda.
- **¿Por qué el 31×31 usa celdas de 15 mm y no las de 40 mm del 7×7?** Con
  40 mm el tablero mediría 1,24 m. En este laberinto cada pasillo mide una
  celda, así que se buscó el tamaño más pequeño en el que la bola (12 mm) cabe
  con algo de holgura y la cámara la sigue viendo bien.
- **¿Por qué las placas S y G no son rojas?** Porque el sistema encuentra la
  bola por su color rojo; una placa roja la confundiría.
- **¿El 31×31 probó varias entradas y salidas, como el 7×7?** No, solo S→G
  (5 de 5). Probar otros pares es el siguiente paso.
