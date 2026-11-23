// Resolve references as Markdown inline tokens so code examples remain literal.
module.exports = function citations(md, refs) {
  const marker = /^\[@([a-z0-9-]+(?:\s*;\s*@[a-z0-9-]+)*)\]/;
  md.inline.ruler.before('link', 'course_citation', (state, silent) => {
    if (!state.src.startsWith('[@', state.pos)) return false;
    let rest = state.src.slice(state.pos, state.posMax);
    let match = marker.exec(rest);
    if (!match) return false;
    const ids = new Set();
    let consumed = 0;
    while (match) {
      for (const id of match[1].split(/\s*;\s*@/)) ids.add(id);
      consumed += match[0].length;
      rest = rest.slice(match[0].length);
      const gap = rest.match(/^[ \t]*/)[0].length;
      rest = rest.slice(gap);
      match = marker.exec(rest);
      if (match) consumed += gap;
    }
    if (!silent) state.push('course_citation', '', 0).meta = [...ids];
    state.pos += consumed;
    return true;
  });
  const escape = md.utils.escapeHtml;
  md.renderer.rules.course_citation = (tokens, i, options, env) => {
    const numbers = env.citations;
    const links = tokens[i].meta.map(id => {
      if (!Object.hasOwn(refs, id)) throw new Error('Unknown citation: ' + id);
      if (!numbers.has(id)) numbers.set(id, numbers.size + 1);
      const n = numbers.get(id);
      return '<a role="doc-biblioref" href="' + escape(env.citationBase + '#ref-' + id) +
        '" aria-label="Reference ' + n + ': ' + escape(refs[id].short) + '" title="' +
        escape(refs[id].title) + '">' + n + '</a>';
    });
    return '<span class="citation">[' + links.join(', ') + ']</span>';
  };
  return function bibliography(numbers) {
    if (!numbers.size) return '';
    const items = [...numbers.keys()].map(id => {
      const r = refs[id];
      return '<li id="ref-' + id + '">' + escape(r.author) + '. <a href="' + escape(r.url) +
        '">' + escape(r.title) + '</a>.</li>';
    });
    return '<section class="bibliography" role="doc-bibliography" aria-label="References">' +
      '<h2>References</h2><ol>' + items.join('') + '</ol></section>';
  };
};
