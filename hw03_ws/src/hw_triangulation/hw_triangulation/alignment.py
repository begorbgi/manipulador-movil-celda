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
Alinear una toma con el fondo de su misma pose (sin dependencias de ROS).

Con la camara en el robot, cada vez que el brazo regresa a la pose A (o B)
la camara queda con una inclinacion ligeramente distinta: en las fotos del
30-11-2026 la imagen se desplaza hasta ~13 px en vertical (~0.5 grados de
cabeceo) y < 0.5 px en horizontal, sin relacion con la lectura de la pinza.
Ese desplazamiento (a) arruina la resta de fondo en los bordes de las cintas
y (b) cambia el centroide como si la pieza se hubiera movido.

Como el centro de la camara se repite (< 1 mm) y el cambio es casi solo de
orientacion, todo el cuadro se desplaza casi igual: se estima una
traslacion de imagen ``(du, dv)`` contra el fondo de la misma pose
(ECC, subpixel) excluyendo la pieza, y se refieren los pixeles de la toma a
la imagen del fondo: ``uv_ref = uv - (du, dv)``. Asi la geometria (base y
rotacion A -> B) solo se necesita entre los dos FONDOS.
"""

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Alignment:
    """Desplazamiento de la toma respecto al fondo: toma(x + d) ~ fondo(x)."""

    du: float = 0.0
    dv: float = 0.0
    cc: float = 0.0          # correlacion ECC (1 = identico)
    ok: bool = False
    message: str = ''

    def to_reference(self, uv):
        """Pixel de la toma -> pixel equivalente en la imagen del fondo."""
        return float(uv[0]) - self.du, float(uv[1]) - self.dv

    def to_dict(self):
        return {'du': self.du, 'dv': self.dv, 'cc': self.cc, 'ok': self.ok,
                'message': self.message}


def _gray(img):
    if img.ndim == 3:
        img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    return img.astype(np.float32)


def _coarse_shift(ref, img, mask, scale=0.25):
    """Traslacion aproximada (du, dv) con correlacion de fase (a 1/4)."""
    small = [cv2.resize(x, None, fx=scale, fy=scale,
                        interpolation=cv2.INTER_AREA) for x in (ref, img)]
    m = cv2.resize(mask, None, fx=scale, fy=scale,
                   interpolation=cv2.INTER_NEAREST).astype(np.float32) / 255.0
    a, b = [(x - float(x[m > 0].mean())) * m for x in small]
    win = cv2.createHanningWindow(a.shape[::-1], cv2.CV_32F)
    (du, dv), resp = cv2.phaseCorrelate(a, b, win)
    if not np.isfinite(du) or not np.isfinite(dv) or resp < 0.05:
        return 0.0, 0.0
    return float(du) / scale, float(dv) / scale


def estimate_shift(reference, image, exclude=None, sigma=2.0, scale=0.5,
                   max_shift_px=40.0, min_cc=0.8, coarse=True):
    """
    Traslacion ``(du, dv)`` de ``image`` respecto a ``reference``.

    ``exclude``: mascara (uint8/bool, mismo tamano) de pixeles a ignorar
    (la pieza, el tablero). Primero a ``scale`` y luego refinado a resolucion
    completa. Devuelve un ``Alignment``.
    """
    ref = cv2.GaussianBlur(_gray(reference), (0, 0), sigma)
    img = cv2.GaussianBlur(_gray(image), (0, 0), sigma)
    if ref.shape != img.shape:
        return Alignment(message=f'tamanos distintos {ref.shape} {img.shape}')
    mask = np.full(ref.shape, 255, np.uint8)
    if exclude is not None:
        mask[np.asarray(exclude) > 0] = 0
    if mask.mean() < 0.15 * 255:
        return Alignment(message='muy poca area de fondo para alinear')
    crit = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 100, 1e-4)
    warp = np.eye(2, 3, dtype=np.float32)
    if coarse:
        # Tlaloc 30-11: arranque grueso por correlacion de fase. El AMR no se
        # estaciona siempre igual (varios cm de lado) y ECC solo converge si
        # el desplazamiento inicial es chico.
        du0, dv0 = _coarse_shift(ref, img, mask)
        warp[0, 2], warp[1, 2] = du0, dv0
    try:
        if scale < 1.0:
            small = [cv2.resize(x, None, fx=scale, fy=scale,
                                interpolation=cv2.INTER_AREA) for x in (ref, img)]
            msmall = cv2.resize(mask, None, fx=scale, fy=scale,
                                interpolation=cv2.INTER_NEAREST)
            _, warp = cv2.findTransformECC(small[0], small[1], warp,
                                           cv2.MOTION_TRANSLATION, crit,
                                           msmall, 1)
            warp[:, 2] /= scale
        crit = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 200, 1e-5)
        cc, warp = cv2.findTransformECC(ref, img, warp, cv2.MOTION_TRANSLATION,
                                        crit, mask, 1)
    except cv2.error as exc:
        return Alignment(message=f'ECC no convergio: {str(exc).strip()[:80]}')
    du, dv = float(warp[0, 2]), float(warp[1, 2])
    al = Alignment(du=du, dv=dv, cc=float(cc), ok=True)
    if abs(du) > max_shift_px or abs(dv) > max_shift_px:
        al.ok = False
        al.message = (f'desplazamiento ({du:.1f}, {dv:.1f}) px mayor a '
                      f'{max_shift_px:.0f} px: la camara o la escena se movio')
    elif cc < min_cc:
        al.ok = False
        al.message = f'correlacion baja ({cc:.3f} < {min_cc}): fondo distinto'
    return al


def shift_image(image, alignment):
    """Imagen de la toma llevada al marco del fondo (para restar fondo)."""
    m = np.float32([[1, 0, -alignment.du], [0, 1, -alignment.dv]])
    h, w = image.shape[:2]
    return cv2.warpAffine(image, m, (w, h), flags=cv2.INTER_LINEAR,
                          borderMode=cv2.BORDER_REPLICATE)


def box_mask(shape, bbox, margin_px):
    """Mascara con un rectangulo ``bbox = (x, y, w, h)`` agrandado."""
    mask = np.zeros(shape[:2], np.uint8)
    x, y, w, h = (int(round(c)) for c in bbox)
    cv2.rectangle(mask, (x - margin_px, y - margin_px),
                  (x + w + margin_px, y + h + margin_px), 255, -1)
    return mask


def hull_mask(shape, points, margin_px):
    """Mascara con el casco convexo de ``points`` agrandado ``margin_px``."""
    mask = np.zeros(shape[:2], np.uint8)
    hull = cv2.convexHull(np.asarray(points, np.float32).reshape(-1, 1, 2))
    cv2.fillConvexPoly(mask, hull.astype(np.int32), 255)
    if margin_px > 0:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                      (2 * margin_px + 1, 2 * margin_px + 1))
        mask = cv2.dilate(mask, k)
    return mask
