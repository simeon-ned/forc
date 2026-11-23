import { test, expect } from "@playwright/test";

for (const task of ["hover", "cartpole", "go2", "g1", "balance", "upright", "stance"]) {
  test("Run, pause and reset " + task, async ({ page }) => {
    const failures = [];
    page.on("pageerror", (error) => failures.push(error.message));
    await page.goto("experiments/control/?task=" + task);
    const run = page.locator("#run");
    await expect(run).toBeEnabled({ timeout: 30000 });
    await expect(page.locator("#robot-view canvas")).toBeVisible();
    if (task === "go2") {
      await page.locator("#lab-settings > summary").click();
      await page.getByLabel("Forward (m/s)").fill("0.7");
    }
    await expect(run).toHaveText("Pause");
    await expect(page.locator("#time")).not.toHaveText(/^(0.00|0.02) s$/);
    await page.waitForFunction(
      () => parseFloat(document.querySelector("#time").textContent) > 0.7,
    );
    if (task === "stance") {
      // The pulse at 1 s should produce an excursion, then decay in single support.
      await page.waitForFunction(() => parseFloat(document.querySelector("#signal").textContent.split(" ")[1]) > 2.5);
    }
    if (task === "stance" || task === "upright") {
      await page.waitForFunction(t => parseFloat(document.querySelector("#time").textContent) > t,
        task === "stance" ? 6 : 4);
    }
    await page.getByRole("button", { name: "Pause" }).click();
    const signal = await page.locator("#signal").innerText();
    expect(signal).not.toMatch(/NaN|Infinity/);
    if (task === "stance") {
      expect(Math.abs(Number(signal.split(" ")[1]))).toBeLessThan(1);
      expect(Number(signal.match(/clearance ([\d.]+) cm/)[1])).toBeGreaterThan(18);
    }
    if (task === "upright") {
      expect(Math.abs(Number(signal.split(" ")[1]))).toBeLessThan(0.005);
      expect(Math.abs(Number(signal.match(/cart ([-\d.]+) m/)[1]))).toBeLessThan(0.005);
    }
    if (task === "go2")
      expect(Number(signal.split(" ")[1])).toBeGreaterThan(0.15);
    if (task === "hover") {
      for (const id of ["#position-error", "#rotation-error"]) {
        expect((await page.locator(id).innerText()).trim().split(/\s+/).map(Number).every(Number.isFinite)).toBe(true);
      }
    }
    await page.getByRole("button", { name: "Reset" }).click();
    await expect(page.locator("#time")).toHaveText(
      task === "balance" ? "0.02 s" : "0.00 s",
    );
    expect(failures).toEqual([]);
  });
}

test("P03 embeds run on scroll and compare arm controllers from the same release", async ({page}) => {
  await page.setViewportSize({width: 390, height: 850});
  await page.goto("practices/p03-manipulator/");
  const errors = [];
  page.on("pageerror", err => errors.push(err.message));
  for (const robot of ["ur5e", "panda"]) {
    const frame = page.locator('iframe[src*="task=' + robot + '"]');
    const lab = frame.contentFrame();
    await frame.scrollIntoViewIfNeeded();
    await expect(lab.locator("#run")).toHaveText("Pause");
    await expect(lab.locator("#robot-view canvas")).toBeVisible();
    await lab.locator("#lab-settings > summary").click();
    const controller = lab.getByLabel("Controller", {exact:true});
    if (robot === "ur5e") {
      await lab.getByLabel("Reach duration").selectOption("0.75");
      await expect(lab.locator("#signal")).toContainText("reach RMS 24.04 mrad · holding");
      await controller.selectOption("id");
      await expect(lab.locator("#signal")).toContainText("reach RMS 0.42 mrad · holding");
    } else {
      await controller.selectOption("raw");
      await lab.locator("#motion-stage").scrollIntoViewIfNeeded();
      await expect.poll(async () => parseFloat((await lab.locator("#signal").innerText()).split(" ")[1]),
        {timeout:15000})
        .toBeGreaterThan(10);
      await controller.selectOption("hold");
      await expect(lab.locator("#signal")).toContainText("Measured 0.000");
      await lab.locator("#push").click();
      await lab.locator("#motion-stage").scrollIntoViewIfNeeded();
      await expect.poll(async () => parseFloat((await lab.locator("#signal").innerText()).split(" ")[1]),
        {timeout:15000, intervals:[50,100]})
        .toBeGreaterThan(0.1);
    }
  }
  expect(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth)).toBe(true);
  expect(errors).toEqual([]);
});

test("hover effort weights change the first four thrusts for the same six-axis release", async ({ page }) => {
  await page.goto("experiments/control/?task=hover");
  await page.getByRole("button", { name: "Pause" }).click();
  await page.locator("#reset").click();
  await page.locator(".sim-plots > summary").click();
  const read = async id => (await page.locator(id).innerText()).trim().split(/\s+/).map(Number);
  const check = async (id, expected) => {
    const values = await read(id);
    expect(values).toHaveLength(expected.length);
    values.forEach((v, i) => expect(v).toBeCloseTo(expected[i], 2));
  };
  await check("#requested-thrust", [0.337, -2.859, 2.820, 8.187]);
  await check("#applied-thrust", [0.337, 0, 2.820, 8.187]);
  await page.locator("#lab-settings > summary").click();
  await page.getByLabel("Rotor effort weight").selectOption("effortGain");
  await check("#position-error", [0.15, -0.10, 0.12]);
  await check("#rotation-error", [0.12, 0.20, -0.15]);
  await check("#applied-thrust", [2.100, 0.610, 3.196, 5.443]);
  expect(await read("#applied-thrust")).toEqual(await read("#requested-thrust"));
});

test("LQR notes expose optional math and a lecture-sized, draggable hover experiment", async ({ page }) => {
  await page.setViewportSize({ width: 390, height: 850 });
  await page.goto("notes/05-lqr/");
  const examples = await page.locator("iframe.lecture-experiment").evaluateAll(frames =>
    frames.map(frame => new URL(frame.src).searchParams.get("task")));
  expect(examples).toEqual(["upright", "hover", "stance"]);
  const derivations = page.locator("details.derivation");
  await expect(derivations).toHaveCount(5);
  for (const detail of await derivations.all()) {
    await detail.locator("summary").focus();
    await page.keyboard.press("Enter");
    await expect(detail.locator(".katex-display").first()).toBeVisible();
    await detail.locator("summary").click();
  }
  const frame = page.locator('iframe.lecture-experiment[src*="task=hover"]');
  await frame.scrollIntoViewIfNeeded();
  const lab = frame.contentFrame();
  await expect(lab.locator("#run")).toBeEnabled();
  await expect(lab.locator("#experiment-list")).toBeHidden();
  await expect(lab.locator("#lab-settings")).not.toHaveAttribute("open", "");
  const initialHeight = (await frame.boundingBox()).height;
  await lab.locator("#lab-settings > summary").click();
  expect(Math.abs((await frame.boundingBox()).height - initialHeight)).toBeLessThan(2);
  await lab.getByLabel("Initial pose", {exact:true}).selectOption("trim");
  await lab.getByLabel("Force limit (N)").fill("12");
  await lab.locator("#lab-settings > summary").click();
  const stage = lab.locator("#motion-stage");
  for (const sign of [1, -1]) {
    await stage.scrollIntoViewIfNeeded();
    const box = await stage.boundingBox();
    const x = box.x + box.width / 2, y = box.y + box.height / 2;
    await page.mouse.move(x, y);
    await page.keyboard.down("Control");
    await page.mouse.down({button:"right"});
    await page.mouse.move(x + sign * box.width / 3, y);
    await expect(lab.locator("#force-value")).toHaveText("12.0 N");
    await expect.poll(async () => {
      const signal = await lab.locator("#signal").innerText();
      return sign * Number(signal.match(/ · x ([-.\d]+) m/)[1]);
    }).toBeGreaterThan(0.005);
    await page.mouse.up({button:"right"});
    await page.keyboard.up("Control");
    await expect(lab.locator("#force-value")).toHaveText("0.0 N");
    await lab.locator("#reset").click();
  }
  expect(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth)).toBe(true);
});

test("experiment directory, recordings and presentation links use their lecture context", async ({ page }) => {
  await page.goto("experiments/control/");
  await expect(page.locator("#experiment-list")).toBeVisible();
  await page.getByRole("link", {name:"Inspect fixed-support balance on G1"}).click();
  await expect(page.getByLabel("Controller")).toHaveValue("MPC");
  await page.locator("#lab-settings > summary").click();
  await expect(page.locator("#disturbance")).toBeVisible();
  await page.goto("lectures/05-lqr/");
  await page.waitForFunction(() => window.Reveal?.isReady());
  const link = page.locator(".slides section a[data-preview-link]").first();
  await link.evaluate(a => Reveal.slide(Reveal.getIndices(a.closest("section")).h));
  await link.click();
  const preview = page.frameLocator(".r-overlay iframe");
  await expect(preview.locator("#run")).toBeEnabled();
  const fullscreen = preview.locator(".sim-fullscreen");
  await fullscreen.click();
  await expect(fullscreen).toHaveText("Exit fullscreen");
  expect(await fullscreen.evaluate(() => document.fullscreenElement?.classList.contains("sim-window"))).toBe(true);
  await fullscreen.click();
  await expect(fullscreen).toHaveText("Fullscreen");
  await expect(page).toHaveURL(/lectures\/05-lqr\//);
});

test("scrolling into a cold hover starts its clock when the model arrives", async ({ page }) => {
  await page.setViewportSize({width: 390, height: 780});
  // Exercise the reader's own scroll path even if a nested observer has
  // delivered no notifications yet.
  await page.addInitScript(() => {
    if (window.frameElement?.classList.contains("lecture-experiment")) {
      window.IntersectionObserver = class extends IntersectionObserver {
        observe(target) {
          if (target.id !== "motion-stage") super.observe(target);
        }
      };
    }
  });
  let releaseModel;
  const modelGate = new Promise(resolve => { releaseModel = resolve; });
  await page.route("**/data/hover.json", async route => {
    await modelGate;
    await route.continue();
  });
  try {
    await page.goto("notes/05-lqr/");
    const frame = page.locator('iframe[src*="task=hover"]');
    const lab = frame.contentFrame();
    await frame.evaluate(el => window.scrollBy(0, el.getBoundingClientRect().top - innerHeight - 150));
    await page.mouse.move(170, 400);
    await page.mouse.wheel(0, 480);
    await expect(frame).toHaveAttribute("data-scene-visible", "true");
    releaseModel();
    const clock = lab.locator("#time");
    await expect.poll(async () => parseFloat(await clock.innerText())).toBeGreaterThan(0.15);
    await expect(lab.locator("#robot-view canvas")).toBeVisible();
    await expect(lab.locator("#scene")).toBeHidden();
    await expect(lab.getByLabel("Initial pose", {exact: true}).locator("option"))
      .toHaveText(["Coupled six-axis error", "At trim", "Custom"]);
    await page.evaluate(() => window.scrollTo(0, 0));
    await expect(lab.locator("#run")).toHaveText("Run");
    const paused = await clock.innerText();
    await frame.scrollIntoViewIfNeeded();
    await expect(clock).not.toHaveText(paused);
  } finally {
    releaseModel();
  }
});

test("an embedded scene runs in view and remembers an explicit Space pause", async ({ page }) => {
  await page.goto("notes/05-lqr/");
  const frame = page.locator('iframe.lecture-experiment[src*="task=hover"]');
  const lab = frame.contentFrame();
  await frame.scrollIntoViewIfNeeded();
  await expect(lab.locator("#run")).toHaveText("Pause");
  await lab.locator("#motion-stage").focus();
  await page.keyboard.press("Space");
  await expect(lab.locator("#run")).toHaveText("Run");
  const paused = await lab.locator("#time").innerText();
  await page.evaluate(() => window.scrollTo(0, 0));
  await frame.scrollIntoViewIfNeeded();
  await expect(lab.locator("#time")).toHaveText(paused);
  await lab.locator("#motion-stage").focus();
  await page.keyboard.press("Space");
  await expect(lab.locator("#run")).toHaveText("Pause");
  await page.evaluate(() => window.scrollTo(0, 0));
  await expect(lab.locator("#run")).toHaveText("Run");
  await frame.scrollIntoViewIfNeeded();
  await expect(lab.locator("#run")).toHaveText("Pause");
  await expect(lab.locator("#time")).not.toHaveText(paused);
});

for (const task of ["g1", "balance"]) {
  test("drag branches the G1 " + task + " recording into live physics", async ({ page }) => {
    await page.goto("experiments/control/?task=" + task);
    await expect(page.locator("#run")).toHaveText("Pause");
    await expect(page.locator("#status")).toContainText("Recorded rollout");
    const scene = page.locator("#motion-stage");
    const box = await scene.boundingBox();
    const x = box.x + box.width / 2, y = box.y + box.height / 2;
    await page.mouse.move(x, y);
    await page.mouse.down();
    await page.mouse.move(x + 100, y);
    await page.mouse.up();
    await expect(page.locator("#status")).toContainText("Recorded rollout");
    await page.keyboard.down("Control");
    await page.mouse.down({button:"right"});
    await page.mouse.move(x + 180, y);
    await expect(page.locator("#status")).toContainText("recorded commands held open-loop");
    await expect(page.locator("#force-value")).toBeVisible();
    await page.mouse.up({button:"right"});
    await page.keyboard.up("Control");
    await expect(page.locator("#signal")).not.toContainText("NaN");
    await page.locator("#reset").click();
    await expect(page.locator("#status")).toContainText("Recorded rollout");
  });
}

test("the finite cart-pole plan repeats while visible", async ({ page }) => {
  await page.goto("experiments/control/?task=cartpole");
  const readTime = async () => parseFloat(await page.locator("#time").textContent());
  await expect.poll(readTime).toBeGreaterThan(1.5);
  await expect.poll(readTime, {intervals: [50]}).toBeLessThan(0.8);
  await expect(page.locator("#run")).toHaveText("Pause");
});

test("orbit moves the camera at rest and Ctrl-left drag twists the hovering X2", async ({ page }) => {
  await page.goto("experiments/control/?task=hover");
  const scene = page.locator("#motion-stage"), run = page.locator("#run");
  await expect(run).toHaveText("Pause");
  await run.click();
  await page.locator("#lab-settings > summary").click();
  await page.getByLabel("Initial pose", {exact:true}).selectOption("trim");
  await page.getByLabel("Target heading (deg)").fill("90");
  await page.locator("#lab-settings > summary").click();
  const before = await page.locator("#robot-view canvas").screenshot();
  const box = await scene.boundingBox(), x = box.x + box.width/2, y = box.y + box.height/2;
  await page.mouse.move(x, y);
  await page.mouse.down();
  await page.mouse.move(x+80,y+10,{steps:5});
  await page.mouse.up();
  expect((await page.locator("#robot-view canvas").screenshot()).equals(before)).toBe(false);
  await expect(page.locator("#time")).toHaveText("0.00 s");
  await expect(page.locator("#force-value")).toBeHidden();
  await page.keyboard.down("Control");
  await page.mouse.down();
  await page.mouse.move(x+155,y-55);
  await expect(page.locator("#force-value")).toContainText("N·m");
  await expect.poll(async () => Math.hypot(...(await page.locator("#rotation-error").textContent()).trim().split(/\s+/).map(Number))).toBeGreaterThan(0.001);
  await page.keyboard.up("Control");
  await expect(page.locator("#force-value")).toBeHidden();
  await page.mouse.up();
});

test("a failed MuJoCo runtime download can be retried in place", async ({page}) => {
  const part = "**/assets/mujoco-*-0.bin";
  await page.route(part, route => route.abort());
  await page.goto("experiments/control/?task=hover");
  const retry = page.getByRole("button", {name: "Retry loading"});
  await expect(retry).toBeVisible();
  await page.unroute(part);
  await retry.click();
  await expect(page.locator("#run")).toBeEnabled();
  await expect(page.locator("#robot-view canvas")).toBeVisible();
  await expect.poll(async () => parseFloat(await page.locator("#time").innerText())).toBeGreaterThan(0);
});
