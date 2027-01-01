"""Exercise the built Pages and offline generators in a local Chrome browser."""

import os
import shutil
from pathlib import Path

from playwright.sync_api import Page, expect, sync_playwright


def verify(page: Page, url: str) -> None:
    """Check browser controls, rendered previews and exported crater and rock meshes."""
    errors = []
    page.on("pageerror", lambda error: errors.append(str(error)))
    page.goto(url)
    crater = page.locator('[data-feature="crater"]')
    rock = page.locator('[data-feature="rock"]')
    expect(crater).to_be_visible()
    expect(rock).to_be_visible()
    assert page.evaluate("document.body.scrollWidth <= innerWidth")
    crater.locator('[data-preset="fresh"]').click()
    expect(crater.locator("dd").nth(2)).to_have_text("40.0 cm")
    crater.locator('[name="age"]').press("End")
    expect(crater.locator("code")).to_contain_text("--age 1 ")
    rock.locator('[data-preset="coarse"]').click()
    expect(rock.locator("dd").first).to_have_text("320")
    rock.locator('[name="diameter"]').press("Home")
    expect(rock.locator(".export")).to_be_disabled()
    expect(rock.locator(".cull")).to_be_visible()
    rock.locator('[data-preset="block"]').click()
    expect(rock.locator("dd").first).to_have_text("5,120")
    rock.locator('[name="wire"]').check()
    rock.locator('[name="orbit"]').press("ArrowRight")
    rock.locator('[name="stage"]').select_option("2")
    for lab, count in [(crater, 80000), (rock, 5120)]:
        assert lab.locator("canvas").evaluate("""c => {
            const pixels = c.getContext('2d').getImageData(150,120,420,220).data;
            return pixels.some((v,i) => i%4 === 0 && v > 100);
        }""")
        with page.expect_download() as downloaded:
            lab.locator(".export").click()
        mesh = downloaded.value.path().read_text()
        assert mesh.count("\nf ") == count
        assert "NaN" not in mesh and "Infinity" not in mesh
    assert not errors, errors


if __name__ == "__main__":
    build = Path("build").resolve()
    with sync_playwright() as pw:
        browser = pw.chromium.launch(
            executable_path=os.environ.get("CHROME") or shutil.which("google-chrome")
        )
        for width, url in [
            (1280, (build / "site/lab.html").as_uri()),
            (390, (build / "Lunar-Gazebo-Field-Guide.html").as_uri() + "#lab"),
        ]:
            page = browser.new_page(viewport={"width": width, "height": 900})
            verify(page, url)
            page.close()
        browser.close()
