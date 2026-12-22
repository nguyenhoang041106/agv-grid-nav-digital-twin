"""Record the preview animation for the README from the built site.

python web/build.py && python web/preview.py      (needs playwright and Pillow)
"""

import base64
import io
import os

from PIL import Image
from playwright.sync_api import sync_playwright

from tests.e2e import ROOT, serve

CAPTURE = """() => new Promise((done) => {
  const canvas = document.querySelector('#drive-canvas'), frames = [];
  document.querySelector('#d-restart').click();
  const timer = setInterval(() => {
    frames.push(canvas.toDataURL('image/png'));
    if (document.querySelector('#d-msg').textContent.startsWith('Arrived') || frames.length > 200) {
      clearInterval(timer);
      done(frames);
    }
  }, 120);
})"""


def main():
    url = serve()
    with sync_playwright() as p:
        browser = p.chromium.launch()
        page = browser.new_page(viewport={"width": 1100, "height": 800})
        page.goto(url)
        page.wait_for_function("document.querySelector('#d-time').textContent !== ''")
        frames = page.evaluate(CAPTURE)
        browser.close()
    images = [Image.open(io.BytesIO(base64.b64decode(f.split(",")[1]))).convert("RGB") for f in frames]
    images = [im.resize((420, round(420 * im.height / im.width)), Image.LANCZOS) for im in images]
    palette = images[len(images) // 2].quantize(colors=64)
    images = [im.quantize(palette=palette, dither=Image.Dither.NONE) for im in images]
    out = os.path.join(ROOT, "docs", "web-demo.gif")
    images[0].save(out, save_all=True, append_images=images[1:], loop=0,
                   duration=[120] * (len(images) - 1) + [1500])
    print(out, len(images), "frames,", os.path.getsize(out) // 1024, "KB")


if __name__ == "__main__":
    main()
