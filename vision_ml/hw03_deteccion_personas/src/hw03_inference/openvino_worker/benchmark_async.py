#!/usr/bin/env python3
"""Benchmark NCS1: 1 vs 2 solicitudes asincronas."""

import time
import cv2
import numpy as np
from openvino.inference_engine import IECore

MODEL_XML = "/work/models/mobilenet-ssd.xml"
MODEL_BIN = "/work/models/mobilenet-ssd.bin"
IMAGE = "/work/test_data/input.jpg"

N = 20


def benchmark(executable, input_name, tensor, active_requests):
    """Procesa N imagenes manteniendo ocupadas las solicitudes disponibles."""

    requests = executable.requests[:active_requests]
    pending = {}
    durations = []
    completed_ids = set()

    next_frame = 0
    start_total = time.monotonic()

    while len(completed_ids) < N:

        # Iniciar inferencias en solicitudes libres.
        for slot in range(active_requests):
            if slot not in pending and next_frame < N:
                requests[slot].async_infer({input_name: tensor})

                pending[slot] = {
                    "frame_id": next_frame,
                    "start": time.monotonic()
                }

                next_frame += 1

        # Revisar solicitudes sin bloquear.
        for slot in list(pending.keys()):
            status = requests[slot].wait(0)

            if status == 0:
                info = pending.pop(slot)

                elapsed = (
                    time.monotonic() - info["start"]
                ) * 1000.0

                durations.append(elapsed)
                completed_ids.add(info["frame_id"])

            elif status != -9:
                raise RuntimeError(
                    "Error en request {}: {}".format(slot, status)
                )

        if time.monotonic() - start_total > 15:
            raise RuntimeError("Timeout del benchmark")

        time.sleep(0.001)

    total = time.monotonic() - start_total

    print("\nSolicitudes activas:", active_requests)
    print("Frames completos: {}/{}".format(len(completed_ids), N))
    print("Tiempo total: {:.3f} s".format(total))
    print("Latencia media: {:.2f} ms".format(
        sum(durations) / len(durations)
    ))
    print("Rendimiento: {:.2f} FPS".format(N / total))

    return N / total


def main():
    print("Cargando imagen y modelo...", flush=True)

    frame = cv2.imread(IMAGE)

    if frame is None:
        raise RuntimeError("Imagen no encontrada")

    ie = IECore()
    network = ie.read_network(
        model=MODEL_XML,
        weights=MODEL_BIN
    )

    input_name = next(iter(network.inputs))
    _, channels, height, width = network.inputs[input_name].shape

    resized = cv2.resize(frame, (width, height))
    tensor = resized.transpose(2, 0, 1)
    tensor = tensor.reshape(1, channels, height, width)
    tensor = np.ascontiguousarray(tensor, dtype=np.float32)

    executable = ie.load_network(
        network=network,
        device_name="MYRIAD",
        num_requests=2
    )

    print("Dispositivo: MYRIAD", flush=True)
    print("Modelo cargado correctamente", flush=True)

    fps1 = benchmark(executable, input_name, tensor, 1)
    fps2 = benchmark(executable, input_name, tensor, 2)

    print("\n========== COMPARACION ==========")
    print("1 solicitud: {:.2f} FPS".format(fps1))
    print("2 solicitudes: {:.2f} FPS".format(fps2))
    print("Relacion: {:.2f}x".format(fps2 / fps1))
    print("=================================")


if __name__ == "__main__":
    main()
