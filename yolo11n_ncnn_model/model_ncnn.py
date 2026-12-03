"""
Authors:  Diego Saenz, Jorge Hernández, Ana Cardona
@file    model_ncnn.py
@brief   Prueba del modelo YOLO11n exportado a NCNN.
@note    Carga el modelo, le pasa una imagen aleatoria y muestra la salida.
         No sirve para medir precisión: solo comprueba que el modelo carga y corre.
"""
import numpy as np   # Conversión de los datos de salida de NCNN a arreglos
import ncnn          # Motor de inferencia ligero (el que usa la Raspberry Pi)
import torch         # Se usa para crear la entrada de prueba y empaquetar la salida


def test_inference():
    """
    @brief  Ejecuta una inferencia del modelo YOLO11n (NCNN) con una entrada aleatoria.
    @return Tensor con la salida del modelo (forma [1, canales, anclas]);
            si el modelo tuviera varias salidas, devuelve una tupla de tensores.
    @note   Las rutas del modelo son relativas: el script debe ejecutarse desde la
            carpeta que contiene yolo11n_ncnn_model/.
    """
    torch.manual_seed(0)  # Semilla fija: la "imagen" aleatoria es siempre la misma (resultado reproducible)

    # Imagen falsa: [lote=1, canales RGB=3, alto=320, ancho=320], valores entre 0 y 1
    in0 = torch.rand(1, 3, 320, 320, dtype=torch.float)
    out = []  # Aquí se guardan las salidas del modelo

    # "with" libera automáticamente la memoria de NCNN al terminar
    with ncnn.Net() as net:
        net.load_param("yolo11n_ncnn_model/model.ncnn.param")  # Estructura de la red (capas)
        net.load_model("yolo11n_ncnn_model/model.ncnn.bin")    # Pesos entrenados

        # El "extractor" es quien ejecuta la inferencia sobre la red cargada
        with net.create_extractor() as ex:
            # squeeze(0) quita la dimensión del lote: NCNN espera [3, 320, 320].
            # clone() hace una copia propia, para que NCNN no dependa de la memoria de numpy.
            ex.input("in0", ncnn.Mat(in0.squeeze(0).numpy()).clone())

            # extract devuelve (código_de_error, resultado). El "_" ignora el código.
            _, out0 = ex.extract("out0")

            # Mat de NCNN -> numpy -> tensor, y unsqueeze(0) vuelve a añadir la dimensión del lote
            out.append(torch.from_numpy(np.array(out0)).unsqueeze(0))

    # Si hay una sola salida se devuelve directo; si hay varias, como tupla
    if len(out) == 1:
        return out[0]
    else:
        return tuple(out)


if __name__ == "__main__":
    # Solo se ejecuta al correr este archivo directamente (no al importarlo)
    print(test_inference())