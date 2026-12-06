# Copyright 2026 Equipo 3
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Alinear con el fondo de la pose y detectar (sin dependencias de ROS).

Lo usan el nodo y ``replay_triangulation`` (fotos guardadas), para que la
prueba offline corra exactamente el mismo codigo que el robot.

1. Se estima el desplazamiento de la toma contra el fondo de su pose
   (sin la franja inferior, donde se ve la pinza).
2. Se detecta sobre la toma desplazada al marco del fondo.
3. Se re-estima excluyendo la pieza (caja de la deteccion + margen) y se
   detecta de nuevo. El centroide queda en pixeles del FONDO, de modo que
   la base y la rotacion A -> B se miden una vez entre los dos fondos.
"""

from dataclasses import dataclass

import cv2
from hw_triangulation.alignment import (
    Alignment,
    box_mask,
    estimate_shift,
    shift_image,
)
import numpy as np


@dataclass
class AlignParams:
    """Parametros de la alineacion con el fondo."""

    enabled: bool = True
    # Si la alineacion falla la toma se rechaza (sin alinear el error puede
    # ser de ~20 mm).
    required: bool = True
    max_shift_px: float = 40.0
    min_cc: float = 0.8
    # Filas inferiores que no se usan (la pinza aparece abajo y se mueve con
    # la camara, asi que "diria" desplazamiento cero).
    exclude_bottom_px: int = 70
    piece_margin_px: int = 40
    # 3-dic: fraccion de ARRIBA que no se usa para alinear (pared lejana: con el
    # robot estacionado de lado se recorre distinto que la mesa y la pieza).
    exclude_top_frac: float = 0.0


def bottom_mask(shape, rows):
    mask = np.zeros(shape[:2], np.uint8)
    if rows > 0:
        mask[-int(rows):] = 255
    return mask


def fuera_de_roi(shape, detector):
    """3-dic: mascara de lo que queda FUERA del area de interes del detector
    (sillas/personas detras de la mesa): la alineacion tampoco lo usa."""
    p = getattr(detector, 'params', None)
    h, w = shape[:2]
    m = np.zeros((h, w), np.uint8)
    if p is None:
        return m
    x0 = int(w * getattr(p, 'roi_izq', 0.0))
    x1 = w - int(w * getattr(p, 'roi_der', 0.0))
    y0 = int(h * getattr(p, 'roi_arriba', 0.0))
    y1 = h - int(h * getattr(p, 'roi_abajo', 0.0))
    m[:, :] = 255
    m[y0:y1, x0:x1] = 0
    return m


def detect_aligned(detector, background_frame, frame, params=None):
    """
    Devuelve ``(det, alignment, frame_en_marco_del_fondo)``.

    Si la alineacion esta desactivada, ``alignment.ok`` es False con mensaje
    'desactivada' y se detecta sobre la toma original.
    """
    params = params or AlignParams()
    if not params.enabled or background_frame is None:
        al = Alignment(message='desactivada')
        return detector.detect(frame), al, frame
    bottom = bottom_mask(frame.shape, params.exclude_bottom_px)
    bottom = cv2.bitwise_or(bottom, fuera_de_roi(frame.shape, detector))
    if params.exclude_top_frac > 0:
        bottom[:int(frame.shape[0] * params.exclude_top_frac), :] = 255
    kw = {'max_shift_px': params.max_shift_px, 'min_cc': params.min_cc}
    al = estimate_shift(background_frame, frame, exclude=bottom, **kw)
    work = _shift_fill(frame, al, background_frame) if al.ok else frame
    det = detector.detect(work)
    if det.found:
        exclude = cv2.bitwise_or(
            bottom, box_mask(frame.shape, det.bbox, params.piece_margin_px))
        al2 = estimate_shift(background_frame, frame, exclude=exclude, **kw)
        if al2.ok:
            al = al2
            work = _shift_fill(frame, al, background_frame)
            det = detector.detect(work)
    return det, al, work


def _shift_fill(frame, al, background_frame):
    """Toma llevada al marco del fondo; la franja que queda fuera de la toma
    se rellena con el fondo (asi no aparece como objeto en la resta)."""
    work = shift_image(frame, al)
    if abs(al.du) < 1.0 and abs(al.dv) < 1.0:
        return work
    h, w = frame.shape[:2]
    m = np.float32([[1, 0, -al.du], [0, 1, -al.dv]])
    valid = cv2.warpAffine(np.full((h, w), 255, np.uint8), m, (w, h),
                           flags=cv2.INTER_NEAREST,
                           borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    valid = cv2.erode(valid, np.ones((5, 5), np.uint8))
    work[valid == 0] = background_frame[valid == 0]
    return work
