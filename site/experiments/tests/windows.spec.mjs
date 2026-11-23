import {test, expect} from "@playwright/test";

for (const [lecture, selector] of [
  ["01-modeling", "iframe.lecture-experiment"],
  ["05-lqr", 'iframe[src*="task=hover"]'],
]) {
  test(lecture + " has in-scene panels and reversible fullscreen", async ({page}, info) => {
    await page.setViewportSize({width: 420, height: 850});
    await page.goto("notes/" + lecture + "/");
    const iframe = page.locator(selector);
    await iframe.scrollIntoViewIfNeeded();
    const lab = iframe.contentFrame();
    const studio = lab.locator(".sim-window");
    const controls = studio.getByText("Controls", {exact:true});
    const plots = studio.getByText("Plots", {exact:true});
    const button = studio.locator(".sim-fullscreen");
    await expect(button).toHaveText("Fullscreen");
    await controls.click();
    await expect(studio.locator(".sim-pane").first()).toBeVisible();
    const before = await iframe.boundingBox();
    await plots.click();
    await expect(studio.locator(".sim-plots .sim-pane")).toBeVisible();
    await expect(studio.locator(".sim-pane").first()).toBeHidden();
    expect(Math.abs((await iframe.boundingBox()).height-before.height)).toBeLessThan(2);
    await button.click();
    await expect(button).toHaveText("Exit fullscreen");
    expect(await studio.evaluate(el => document.fullscreenElement === el)).toBe(true);
    await expect(studio.locator(".sim-plots .sim-pane")).toBeVisible();
    await button.click();
    await expect(button).toHaveText("Fullscreen");
    expect(await studio.evaluate(() => document.fullscreenElement)).toBeNull();
    await plots.click();
    await expect(studio.locator(".sim-plots .sim-pane")).toBeHidden();
    await iframe.screenshot({path:info.outputPath("embedded-viewer.png")});
  });
}
