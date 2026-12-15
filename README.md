# Kibo-RPC 7 - Base con /ctl/command

Hasta ahora lo tenemos como: 

## Qué hace
- Lee los checkpoints y los ordena con Held-Karp para recorrerlos en el mejor orden.
- Mueve el robot a cada checkpoint con `/ctl/command`.
- Si no queda bien posicionado, repite el movimiento una vez.

## Resultado que se debe corregir porque el lim max de tiempo es 300
En nivel `veryhard`: **363 s**, pasando los 12 checkpoints.
11 salieron en Lv3 y uno (el 12) en Lv2.

## Qué se debe mejorar
Cada tramo con `/ctl/command` tarda entre 20 y 50 s,entonces para bajar de 300 s hay que mover el robot más rápido.

- Una idea es usar `/ctl/wrench` para usar fuerza y torque y que se controle cómo acelera y frena ya que ahora no lo hace.
- Mirar como se trabaja lo de la cámara y que otros algoritmos se pueden usar para optimizar la ruta
