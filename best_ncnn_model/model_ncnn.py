"""
@Authors:  Diego Saenz, Jorge Hernández, Ana Cardona
@file    model_ncnn.py
@brief   Prueba del modelo entrenado best_ncnn_model (formato NCNN).
@note    Carga el modelo, le pasa una imagen aleatoria de 416x416 y muestra la salida.
         Solo comprueba que el modelo carga y corre; no mide precisión.
"""
import numpy as np   # Conversión de la salida de NCNN a arreglos
import ncnn          # Motor de inferencia ligero (el que corre en la Raspberry Pi)
import torch         # Se usa para crear la entrada de prueba y empaquetar la salida


def test_inference():
    """
    @brief  Ejecuta una inferencia de best_ncnn_model con una entrada aleatoria.
    @return Tensor con la salida del modelo (forma [1, 4 + clases, número de candidatos]);
            si hubiera varias salidas, devuelve una tupla de tensores.
            Con 416×416, YOLO11 genera predicciones en tres escalas (cuadrículas de 52×52, 26×26 y 13×13)
    @note   El tamaño 416x416 debe coincidir con el imgsz usado al exportar el modelo.
            Las rutas del modelo son relativas: el script debe ejecutarse desde la
            carpeta que contiene best_ncnn_model/.
    """
    torch.manual_seed(0)  # Semilla fija: la entrada aleatoria es siempre la misma

    # Imagen falsa: [lote=1, canales RGB=3, alto=416, ancho=416], valores entre 0 y 1
    in0 = torch.rand(1, 3, 416, 416, dtype=torch.float)
    out = []  # Salidas del modelo

    # "with" libera automáticamente la memoria de NCNN al terminar
    with ncnn.Net() as net:
        net.load_param("best_ncnn_model/model.ncnn.param")  # Estructura de la red
        net.load_model("best_ncnn_model/model.ncnn.bin")    # Pesos entrenados

        # Ejecuta la inferencia sobre la red cargada
        with net.create_extractor() as ex:
            # squeeze(0) quita el lote: NCNN espera [3, 416, 416].
            # clone() copia los datos para que NCNN no dependa de la memoria de numpy.
            ex.input("in0", ncnn.Mat(in0.squeeze(0).numpy()).clone())

            # extract devuelve (código_de_error, resultado); "_" ignora el código
            _, out0 = ex.extract("out0")

            # Mat -> numpy -> tensor; unsqueeze(0) vuelve a añadir la dimensión del lote
            out.append(torch.from_numpy(np.array(out0)).unsqueeze(0))

    # Una sola salida se devuelve directa; si hay varias, como tupla
    if len(out) == 1:
        return out[0]
    else:
        return tuple(out)


if __name__ == "__main__":
    # Solo se ejecuta al correr este archivo directamente, no al importarlo
    print(test_inference())