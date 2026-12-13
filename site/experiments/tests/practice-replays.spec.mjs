import {test, expect} from '@playwright/test';

test('manipulator practice renders its sections and a clean downloadable notebook', async ({page}) => {
  await page.setViewportSize({width: 390, height: 850});
  await page.goto('practices/p03-manipulator/');
  const last = page.getByRole('heading', {name: /6\. Use redundancy without moving the tool/}).last();
  await last.scrollIntoViewIfNeeded();
  await expect(last).toBeInViewport();
  expect(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth)).toBe(true);
  const response = await page.request.get('practices/p03-manipulator/torque_control.ipynb');
  expect(response.ok()).toBeTruthy();
  const notebook = await response.json();
  expect(notebook.cells.every(c => !c.outputs?.length)).toBe(true);
});
