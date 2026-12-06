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
Detectores del objeto (sin dependencias de ROS).

El detector por defecto es ``BackgroundSubtractionDetector``: el prisma de
aluminio arenado es gris y la mesa es reflejante, por lo que un umbral por
color no es confiable. Cualquier otro detector (marcador, DNN) solo debe
implementar ``ObjectDetector.detect``.

TODOS los umbrales son PLACEHOLDERS: calibrarlos en el montaje real.
"""

from abc import ABC, abstractmethod
from dataclasses import asdict, dataclass, field

import cv2
import numpy as np


@dataclass
class Detection:
    """Salida de un detector. ``centroid`` es (u, v) en pixeles."""

    found: bool
    centroid: tuple = None
    method: str = ''               # 'top_face' | 'blob' | ''
    bbox: tuple = None             # (x, y, w, h) del blob completo
    blob_area_px: int = 0
    top_face_area_px: int = 0
    top_face_bbox: tuple = None
    threshold_used: float = 0.0
    reflection_suspected: bool = False
    expected_height_px: float = 0.0
    quad: list = None              # 4 esquinas de la placa (plate_quad)
    message: str = ''
    warnings: list = field(default_factory=list)

    def to_dict(self):
        """Representacion serializable a JSON."""
        data = asdict(self)
        for key in ('centroid', 'bbox', 'top_face_bbox'):
            if data[key] is not None:
                data[key] = [float(x) for x in data[key]]
        if data['quad'] is not None:
            data['quad'] = [[float(c) for c in q] for q in data['quad']]
        return data


class ObjectDetector(ABC):
    """Interfaz minima para reemplazar el detector en el futuro."""

    @abstractmethod
    def detect(self, frame_bgr):
        """Devuelve un ``Detection`` para una imagen BGR."""

    def set_background(self, frame_bgr):
        """Guardar una imagen de referencia (opcional segun detector)."""

    def has_background(self):
        """Indica si el detector esta listo para detectar."""
        return True


@dataclass
class BackgroundSubtractionParams:
    """Parametros del detector. Todos son PLACEHOLDERS a calibrar."""

    # Umbral de |frame - fondo| en gris. 0 = Otsu (con piso min_diff).
    diff_threshold: float = 0.0
    min_diff_threshold: float = 15.0
    blur_ksize: int = 5
    open_ksize: int = 5
    close_ksize: int = 15
    # 2000 px es un minimo conservador. A 50 cm con f ~ 1300 px un prisma
    # de ~5 cm de lado ocupa ~130 x 180 px (~20 000 px). Ajustar.
    min_area_px: int = 2000
    # Cara superior = region brillante y uniforme dentro del blob.
    # 0 = umbral de Otsu dentro del blob; >0 = percentil de brillo.
    top_face_percentile: float = 0.0
    top_face_max_local_std: float = 12.0
    top_face_min_fraction: float = 0.05
    # Prueba de reflejo: alto esperado del objeto en pixeles
    # = fy * object_visible_height_m / distance_m.
    fy: float = 1325.0
    distance_m: float = 0.50
    object_visible_height_m: float = 0.07
    reflection_ratio: float = 1.6
    # Punto reportado:
    #  'top_face'   = centroide de la region brillante y uniforme (prisma).
    #  'plate_quad' = cruce de las diagonales del cuadrilatero de la placa
    #                 superior (pieza final, 30-11-2026). En perspectiva es
    #                 la proyeccion exacta del centro fisico de la placa, asi
    #                 que es el MISMO punto 3D en la pose A y en la B.
    centroid_method: str = 'top_face'
    # Filas del blob con ancho >= esta fraccion del maximo = placa (el
    # pedestal es mas angosto y queda fuera).
    plate_min_width_fraction: float = 0.6
    # 3-dic: area de interes. Fraccion de la imagen que se IGNORA en cada
    # borde (0 = nada). Evita sillas/personas detras de la mesa.
    roi_izq: float = 0.0
    roi_der: float = 0.0
    roi_arriba: float = 0.0
    roi_abajo: float = 0.0
    # 3-dic: apertura SOLO para elegir el blob (corta lineas delgadas que pegan la pieza
    # con la orilla de la pared o cintas). 0 = como antes.
    separar_ksize: int = 0


class BackgroundSubtractionDetector(ObjectDetector):
    """Detector por resta de fondo con seleccion de cara superior."""

    def __init__(self, params=None):
        self.params = params or BackgroundSubtractionParams()
        self.background = None
        self.last_mask = None

    def set_background(self, frame_bgr):
        self.background = self._prep(frame_bgr)

    def has_background(self):
        return self.background is not None

    def _prep(self, frame_bgr):
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
        k = int(self.params.blur_ksize)
        if k > 1:
            gray = cv2.GaussianBlur(gray, (k | 1, k | 1), 0)
        return gray

    @staticmethod
    def _kernel(size):
        size = max(1, int(size))
        return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))

    def foreground_mask(self, frame_bgr):
        """Mascara binaria del primer plano y umbral usado."""
        p = self.params
        gray = self._prep(frame_bgr)
        if gray.shape != self.background.shape:
            raise ValueError(
                f'Tamano de imagen {gray.shape} distinto al fondo '
                f'{self.background.shape}')
        diff = cv2.absdiff(gray, self.background)
        if p.diff_threshold > 0:
            thr = float(p.diff_threshold)
        else:
            otsu, _ = cv2.threshold(
                diff, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
            thr = max(float(otsu), float(p.min_diff_threshold))
        _, mask = cv2.threshold(diff, thr, 255, cv2.THRESH_BINARY)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._kernel(p.open_ksize))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._kernel(p.close_ksize))
        h, w = mask.shape[:2]
        x0, x1 = int(w * p.roi_izq), w - int(w * p.roi_der)
        y0, y1 = int(h * p.roi_arriba), h - int(h * p.roi_abajo)
        if (x0, y0, x1, y1) != (0, 0, w, h):
            roi = np.zeros_like(mask)
            roi[y0:y1, x0:x1] = 255
            mask = cv2.bitwise_and(mask, roi)
        return mask, thr, gray

    def detect(self, frame_bgr):
        p = self.params
        if self.background is None:
            return Detection(found=False, message='No hay imagen de fondo.')

        mask, thr, gray = self.foreground_mask(frame_bgr)
        self.last_mask = mask
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return Detection(found=False, threshold_used=thr,
                             message='Sin primer plano tras la resta de fondo.')
        if p.separar_ksize > 0:
            k = self._kernel(p.separar_ksize)
            sel = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
            c_sel, _ = cv2.findContours(sel, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if c_sel:
                elegido = elegir_blob(c_sel, mask.shape, p.min_area_px)
                zona = np.zeros_like(mask)
                cv2.drawContours(zona, [elegido], -1, 255, thickness=cv2.FILLED)
                zona = cv2.dilate(zona, k)
                recorte = cv2.bitwise_and(mask, zona)
                c_rec, _ = cv2.findContours(recorte, cv2.RETR_EXTERNAL,
                                            cv2.CHAIN_APPROX_SIMPLE)
                if c_rec:
                    contours = c_rec
                    self.last_mask = recorte
        largest = elegir_blob(contours, mask.shape, p.min_area_px)
        area = cv2.contourArea(largest)
        if area < p.min_area_px:
            return Detection(
                found=False, threshold_used=thr, blob_area_px=int(area),
                message=f'Blob mayor de {area:.0f} px < min_area_px '
                        f'{p.min_area_px}.')

        x, y, w, h = cv2.boundingRect(largest)
        blob = np.zeros_like(mask)
        cv2.drawContours(blob, [largest], -1, 255, thickness=cv2.FILLED)

        det = Detection(found=True, bbox=(x, y, w, h), blob_area_px=int(area),
                        threshold_used=thr)

        # Prueba de reflejo: prisma + su reflejo en la mesa da un blob
        # mucho mas alto de lo esperado. Se avisa y se restringe la busqueda
        # de la cara superior a la parte de arriba del blob (el reflejo
        # aparece debajo del objeto en la imagen).
        expected_h = p.fy * p.object_visible_height_m / max(p.distance_m, 1e-6)
        det.expected_height_px = float(expected_h)
        search = blob
        if h > p.reflection_ratio * expected_h:
            det.reflection_suspected = True
            det.warnings.append(
                f'Posible reflejo: alto del blob {h} px > '
                f'{p.reflection_ratio:.2f} x esperado {expected_h:.0f} px. '
                'La cara superior se busca solo en la parte alta del blob.')
            search = blob.copy()
            cut = int(y + expected_h)
            search[cut:, :] = 0

        if p.centroid_method == 'plate_quad':
            quad = plate_quad(search, p.plate_min_width_fraction)
            if quad is not None:
                det.quad = [tuple(float(c) for c in q) for q in quad]
                det.centroid = quad_center(quad)
                det.method = 'plate_quad'
                det.message = 'ok'
                return det
            det.warnings.append(
                'No se encontro el cuadrilatero de la placa; se usa '
                'top_face (menos preciso para la pieza final).')

        top = self._top_face(gray, search)
        if top is not None and top[1] >= p.top_face_min_fraction * area:
            (cu, cv), top_area, top_bbox = top
            det.centroid = (cu, cv)
            det.method = 'top_face'
            det.top_face_area_px = int(top_area)
            det.top_face_bbox = top_bbox
        else:
            m = cv2.moments(search, binaryImage=True)
            if m['m00'] == 0:
                m = cv2.moments(blob, binaryImage=True)
            det.centroid = (m['m10'] / m['m00'], m['m01'] / m['m00'])
            det.method = 'blob'
            det.warnings.append(
                'Cara superior no encontrada; se usa el centroide del blob '
                'completo (menos preciso).')
        det.message = 'ok'
        return det

    def _top_face(self, gray, region):
        """Componente brillante y uniforme mas grande dentro de ``region``."""
        p = self.params
        inside = gray[region > 0]
        if inside.size == 0:
            return None
        if p.top_face_percentile > 0:
            level = np.percentile(inside, p.top_face_percentile)
        else:
            level, _ = cv2.threshold(inside.reshape(-1, 1), 0, 255,
                                     cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        g = gray.astype(np.float32)
        mean = cv2.blur(g, (7, 7))
        sq = cv2.blur(g * g, (7, 7))
        local_std = np.sqrt(np.maximum(sq - mean * mean, 0.0))
        cand = ((gray >= level) & (local_std <= p.top_face_max_local_std)
                & (region > 0)).astype(np.uint8) * 255
        cand = cv2.morphologyEx(cand, cv2.MORPH_OPEN, self._kernel(p.open_ksize))
        n, labels, stats, cents = cv2.connectedComponentsWithStats(cand, 8)
        if n <= 1:
            return None
        idx = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        area = int(stats[idx, cv2.CC_STAT_AREA])
        bbox = tuple(int(v) for v in stats[idx, :4])
        return (float(cents[idx][0]), float(cents[idx][1])), area, bbox


def elegir_blob(contours, shape, min_area_px, min_solidez=0.45, margen=3):
    """2-dic (NUC): el blob MAS GRANDE no siempre es la pieza. Si el robot se estaciona un
    poco distinto, las orillas de cintas, del tablero blanco, etc. salen en la resta de fondo y
    a veces forman un blob mas grande (foto A del 2-dic: se detecto la cinta derecha).
    Se prefiere el blob mas grande que (a) no toca la orilla de la imagen y (b) es compacto
    (area / casco convexo >= min_solidez; la pieza es compacta, una L de cinta + orilla no).
    Si ninguno cumple, se usa el mas grande, como antes."""
    h, w = shape[:2]
    buenos = []
    for c in contours:
        a = cv2.contourArea(c)
        if a < min_area_px:
            continue
        x, y, bw, bh = cv2.boundingRect(c)
        if x <= margen or y <= margen or x + bw >= w - margen or y + bh >= h - margen:
            continue
        casco = cv2.contourArea(cv2.convexHull(c))
        if casco <= 0 or a / casco < min_solidez:
            continue
        buenos.append(c)
    return max(buenos or contours, key=cv2.contourArea)


def plate_quad(mask, min_width_fraction=0.6):
    """
    Cuadrilatero de la placa superior dentro de la mascara del blob.

    Se quedan las filas donde el blob es ancho (la placa; el pedestal y su
    base son mas angostos), en el tramo continuo mas largo, y se aproxima su
    casco convexo con 4 vertices. Devuelve un array 4x2 ordenado (angulo
    alrededor del centro) o ``None``.
    """
    m = (np.asarray(mask) > 0).astype(np.uint8)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(m, 8)
    if n <= 1:
        return None
    m = (labels == 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))).astype(np.uint8)
    widths = m.sum(axis=1)
    rows = np.where(widths >= min_width_fraction * widths.max())[0]
    if rows.size < 5:
        return None
    runs = np.split(rows, np.where(np.diff(rows) > 3)[0] + 1)
    run = max(runs, key=len)
    plate = np.zeros_like(m)
    plate[run[0]:run[-1] + 1] = m[run[0]:run[-1] + 1]
    contours, _ = cv2.findContours(plate, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_NONE)
    if not contours:
        return None
    hull = cv2.convexHull(max(contours, key=cv2.contourArea))
    quad = None
    for eps in np.linspace(0.01, 0.1, 30):
        approx = cv2.approxPolyDP(hull, eps * cv2.arcLength(hull, True), True)
        if len(approx) == 4:
            quad = approx.reshape(4, 2).astype(float)
            break
    if quad is None:
        return None
    # El cuadrilatero debe cubrir la placa (si no, la aproximacion fallo).
    if cv2.contourArea(quad.astype(np.float32)) < 0.85 * cv2.contourArea(hull):
        return None
    c = quad.mean(axis=0)
    return quad[np.argsort(np.arctan2(quad[:, 1] - c[1], quad[:, 0] - c[0]))]


def quad_center(quad):
    """Cruce de las diagonales de un cuadrilatero ordenado (4x2)."""
    p = [np.append(np.asarray(q, float), 1.0) for q in quad]
    x = np.cross(np.cross(p[0], p[2]), np.cross(p[1], p[3]))
    return float(x[0] / x[2]), float(x[1] / x[2])


def draw_detection(frame_bgr, det, mask=None):
    """Imagen anotada con la deteccion (para debug)."""
    out = frame_bgr.copy()
    if mask is not None:
        tint = np.zeros_like(out)
        tint[:, :, 1] = mask
        out = cv2.addWeighted(out, 1.0, tint, 0.35, 0)
    color = (0, 255, 0) if det.found else (0, 0, 255)
    if det.bbox is not None:
        x, y, w, h = (int(v) for v in det.bbox)
        cv2.rectangle(out, (x, y), (x + w, y + h), color, 2)
    if det.top_face_bbox is not None:
        x, y, w, h = (int(v) for v in det.top_face_bbox)
        cv2.rectangle(out, (x, y), (x + w, y + h), (255, 200, 0), 2)
    if det.quad is not None:
        pts = np.array(det.quad, np.int32).reshape(-1, 1, 2)
        cv2.polylines(out, [pts], True, (255, 200, 0), 2)
        cv2.line(out, tuple(pts[0, 0]), tuple(pts[2, 0]), (255, 200, 0), 1)
        cv2.line(out, tuple(pts[1, 0]), tuple(pts[3, 0]), (255, 200, 0), 1)
    if det.centroid is not None:
        cu, cv = (int(round(c)) for c in det.centroid)
        cv2.drawMarker(out, (cu, cv), (0, 0, 255), cv2.MARKER_CROSS, 30, 2)
    label = (f'{det.method} {det.centroid[0]:.1f},{det.centroid[1]:.1f}'
             if det.found else f'NO DETECTADO: {det.message}')
    if det.reflection_suspected:
        label += ' | REFLEJO?'
    cv2.putText(out, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
    return out
