#!/usr/bin/env python3
"""HW03: servidor TCP persistente con OpenVINO 2020.3 y NCS1."""

import json
import socket
import struct
import time

import cv2
import numpy as np
from openvino.inference_engine import IECore

HOST = "127.0.0.1"
PORT = 5055

MODEL_XML = "/work/models/mobilenet-ssd.xml"
MODEL_BIN = "/work/models/mobilenet-ssd.bin"

DEVICE = "MYRIAD"
PERSON_CLASS = 15
CONFIDENCE = 0.40

MAX_JSON = 4096
MAX_JPEG = 5 * 1024 * 1024


def receive_exact(sock, size):
    data = bytearray()

    while len(data) < size:
        chunk = sock.recv(min(65536, size - len(data)))

        if not chunk:
            raise ConnectionError("Conexion cerrada")

        data.extend(chunk)

    return bytes(data)


def receive_frame(sock):
    header = receive_exact(sock, 8)
    json_size, image_size = struct.unpack("!II", header)

    if not (0 < json_size <= MAX_JSON):
        raise ValueError("Tamano JSON invalido")

    if not (0 < image_size <= MAX_JPEG):
        raise ValueError("Tamano JPEG invalido")

    metadata = json.loads(
        receive_exact(sock, json_size).decode("utf-8")
    )

    if "frame_id" not in metadata or "stamp" not in metadata:
        raise ValueError("Faltan metadatos")

    image_bytes = receive_exact(sock, image_size)

    frame = cv2.imdecode(
        np.frombuffer(image_bytes, dtype=np.uint8),
        cv2.IMREAD_COLOR
    )

    if frame is None:
        raise ValueError("JPEG invalido")

    return metadata, frame


def send_response(sock, response):
    payload = json.dumps(response).encode("utf-8")
    sock.sendall(struct.pack("!I", len(payload)) + payload)


def main():
    print("Cargando OpenVINO...", flush=True)

    ie = IECore()
    network = ie.read_network(
        model=MODEL_XML,
        weights=MODEL_BIN
    )

    # API compatible con OpenVINO 2020.3.
    input_name = next(iter(network.inputs))
    output_name = next(iter(network.outputs))

    _, channels, height, width = network.inputs[input_name].shape

    executable = ie.load_network(
        network=network,
        device_name=DEVICE,
        num_requests=1
    )

    request = executable.requests[0]

    print("Dispositivo:", DEVICE, flush=True)
    print("Modelo cargado correctamente", flush=True)

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
        server.setsockopt(
            socket.SOL_SOCKET,
            socket.SO_REUSEADDR,
            1
        )

        server.bind((HOST, PORT))
        server.listen(1)

        print("Servidor persistente en puerto", PORT, flush=True)

        while True:
            conn, addr = server.accept()

            with conn:
                conn.settimeout(15)
                print("Cliente conectado:", addr, flush=True)

                processed = 0

                try:
                    while True:
                        metadata, frame = receive_frame(conn)

                        original_h, original_w = frame.shape[:2]

                        resized = cv2.resize(
                            frame, (width, height)
                        )

                        tensor = resized.transpose(2, 0, 1)
                        tensor = tensor.reshape(
                            1, channels, height, width
                        )

                        tensor = np.ascontiguousarray(
                            tensor, dtype=np.float32
                        )

                        start = time.monotonic()

                        request.async_infer({
                            input_name: tensor
                        })

                        status = request.wait(-1)

                        if status != 0:
                            raise RuntimeError(
                                "Inferencia fallo: {}".format(status)
                            )

                        inference_ms = (
                            time.monotonic() - start
                        ) * 1000.0

                        output = request.outputs[output_name]

                        detections = []

                        for det in output[0][0]:
                            image_id, class_id, confidence, \
                                xmin, ymin, xmax, ymax = det

                            if image_id < 0:
                                break

                            if int(class_id) != PERSON_CLASS:
                                continue

                            if confidence < CONFIDENCE:
                                continue

                            # Limitar coordenadas a [0, 1].
                            xmin = float(np.clip(xmin, 0, 1))
                            ymin = float(np.clip(ymin, 0, 1))
                            xmax = float(np.clip(xmax, 0, 1))
                            ymax = float(np.clip(ymax, 0, 1))

                            if xmax <= xmin or ymax <= ymin:
                                continue

                            detections.append({
                                "class_id": PERSON_CLASS,
                                "confidence": float(confidence),
                                "xmin": xmin,
                                "ymin": ymin,
                                "xmax": xmax,
                                "ymax": ymax
                            })

                        response = {
                            "status": "ok",
                            "frame_id": metadata["frame_id"],
                            "stamp": metadata["stamp"],
                            "width": original_w,
                            "height": original_h,
                            "inference_ms": round(inference_ms, 2),
                            "detections": detections
                        }

                        send_response(conn, response)

                        processed += 1

                        print(
                            "Frame:", metadata["frame_id"],
                            "| Inferencia: {:.2f} ms".format(
                                inference_ms
                            ),
                            "| Personas:", len(detections),
                            "| Total:", processed,
                            flush=True
                        )

                except (
                    ConnectionError,
                    BrokenPipeError,
                    socket.timeout,
                    ValueError,
                    KeyError,
                    RuntimeError
                ) as exc:
                    print("Conexion finalizada:", exc, flush=True)

                print(
                    "Esperando nuevo cliente...",
                    flush=True
                )


if __name__ == "__main__":
    main()
