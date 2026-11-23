import test from "node:test";
import assert from "node:assert/strict";
import curriculum from "../../lib/curriculum.cjs";

test("numeric citations keep first-use order, group and reuse sources, and ignore literal code", () => {
  const html = curriculum.render("A [@spong; @siciliano]. Again [@siciliano] [@spong]. Literal `[@missing]`.");
  const numbers = [...html.matchAll(/role="doc-biblioref" href="#ref-([^"]+)"[^>]*>(\d+)</g)]
    .map(m => [m[1], Number(m[2])]);
  assert.deepEqual(numbers, [["spong",1],["siciliano",2],["siciliano",2],["spong",1]]);
  assert.equal((html.match(/<li id="ref-/g) || []).length, 2);
  assert.match(html, /<code>\[@missing\]<\/code>/);
  assert.throws(() => curriculum.render("[@missing]"), /Unknown citation/);
  assert.match(curriculum.render("[@siciliano]"), /Reference 1:/);
});

test("slides link to the matching lecture bibliography entry", () => {
  for (const lecture of curriculum.modules) {
    for (const slide of lecture.slides) {
      for (const link of (slide.content+slide.speakerNotes).matchAll(/role="doc-biblioref" href="([^"]+)#ref-([^"]+)"[^>]*>(\d+)</g)) {
        assert.ok(link[1].endsWith(lecture.notes_url));
        assert.equal(lecture.cited[Number(link[3])-1].id, link[2]);
      }
    }
  }
});
