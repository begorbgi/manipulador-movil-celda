# Reporte final en formato IEEE

Fuente LaTeX del reporte (clase `IEEEtran`, modo *journal*, en español).

- `main.tex`: el reporte.
- `figs/`: fotos, capturas del CAD, mapa y gráficas. Las gráficas se generan con [`../pruebas/graficas/graficas.py`](../pruebas/graficas/graficas.py).
- `IEEEtran.cls`: clase de IEEE.

Para compilarlo en Overleaf: **New Project → Upload Project** con un zip de esta carpeta. Localmente:

```bash
pdflatex main.tex && pdflatex main.tex
```

Los diagramas están dibujados con TikZ dentro de `main.tex`.
