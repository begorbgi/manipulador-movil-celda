# Reporte final en formato IEEE

Fuente LaTeX del reporte (clase `IEEEtran`, modo *journal*, en español).

- [`Reporte_final_Equipo3.pdf`](Reporte_final_Equipo3.pdf): el reporte final compilado en Overleaf (versión entregada).
- `main.tex`: la fuente del reporte.
- `figs/`: fotos, capturas del CAD, mapa y gráficas. Las gráficas se generan con [`../pruebas/graficas/graficas.py`](../pruebas/graficas/graficas.py).
- `IEEEtran.cls`: clase de IEEE.

Para compilarlo en Overleaf: **New Project → Upload Project** con un zip de esta carpeta. Localmente:

```bash
pdflatex main.tex && pdflatex main.tex
```

Los diagramas están dibujados con TikZ dentro de `main.tex`.
