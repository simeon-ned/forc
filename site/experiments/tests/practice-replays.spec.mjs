import {test, expect} from '@playwright/test';

test('worked manipulator practice plays every saved run and reaches the final exercise', async ({page}) => {
  await page.setViewportSize({width: 390, height: 850});
  await page.goto('practices/p03-manipulator/');
  const videos = page.locator('.practice-body video');
  const labels = ['Joint PD', 'PD + gravity', 'Inverse dynamics', '24 N m cap',
    'Cartesian PD', 'Raw posture', 'Projected posture'];
  await expect(videos).toHaveCount(labels.length);
  for (const [index, label] of labels.entries()) {
    const player = videos.nth(index);
    await expect(player).toHaveAccessibleName(label);
    await player.scrollIntoViewIfNeeded();
    await player.evaluate(video => { video.muted = true; return video.play(); });
    await expect.poll(() => player.evaluate(video => video.currentTime)).toBeGreaterThan(0);
    expect(await player.evaluate(video => [video.videoWidth, video.videoHeight])).toEqual([1280, 720]);
    await player.evaluate(video => video.pause());
  }
  const last = page.getByRole('heading', {name: '7. Continue in the Panda script'});
  await last.scrollIntoViewIfNeeded();
  await expect(last).toBeInViewport();
  await expect(page.locator('.practice-body a[href="panda_cube.py"]').last()).toBeVisible();
  expect(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth)).toBe(true);
  await page.setViewportSize({width: 1440, height: 900});
  const size = await videos.first().boundingBox();
  expect(size.width).toBeGreaterThan(720);
  const link = page.getByRole('link', {name: 'download the worked notebook'});
  const response = await page.request.get(await link.evaluate(a => a.href));
  expect(response.ok()).toBeTruthy();
  const notebook = await response.json();
  expect(notebook.cells.at(-1).source.join('')).toContain('## 7.');
  const recordings = notebook.cells.flatMap(c => c.outputs || []).filter(o => o.data?.['video/mp4']);
  expect(recordings.map(o => o.metadata.course_caption)).toEqual(labels);
  expect(recordings.every(o => o.data['image/gif'])).toBe(true);
});
