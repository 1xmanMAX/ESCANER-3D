"""Genera la hoja imprimible de marcadores AprilTag tag36h11 (A4, uno por página).
Uso: python marcadores.py <carpeta apriltag-imgs/tag36h11> <salida.pdf> [cuántos]
Imágenes: https://github.com/AprilRobotics/apriltag-imgs (BSD-2)."""
import sys
from PIL import Image, ImageDraw, ImageFont

src, out, n = sys.argv[1], sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 12
DPI = 150
mm = lambda v: round(v / 25.4 * DPI)
pages = []
for i in range(n):
    tag = Image.open(f"{src}/tag36_11_{i:05d}.png").convert("L").resize((mm(175), mm(175)), Image.NEAREST)
    page = Image.new("L", (mm(210), mm(297)), 255)
    x, y = (page.width - tag.width) // 2, mm(35)
    page.paste(tag, (x, y))
    d = ImageDraw.Draw(page)
    f = lambda s: ImageFont.load_default(size=mm(s))
    d.text((page.width // 2, y + tag.height + mm(12)), f"TAG {i}", font=f(14), fill=0, anchor="mm")
    d.text((page.width // 2, y + tag.height + mm(26)),
           "ESCANER-3D · tag36h11 · el punto medido es el CENTRO del marcador", font=f(4.5), fill=0, anchor="mm")
    d.text((page.width // 2, y + tag.height + mm(34)),
           "Pegar plano y sin arrugas. Imprimir al 100 % (lado negro: 14 cm).", font=f(4.5), fill=0, anchor="mm")
    pages.append(page)
pages[0].save(out, save_all=True, append_images=pages[1:], resolution=DPI)
