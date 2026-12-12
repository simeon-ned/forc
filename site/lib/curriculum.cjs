const fs = require("node:fs");
const path = require("node:path");
const yaml = require("js-yaml");
const MarkdownIt = require("markdown-it");
const anchor = require("markdown-it-anchor");
const texmath = require("markdown-it-texmath");
const katex = require("katex");
const root = path.resolve(__dirname, "../..");
const read = p => fs.readFileSync(path.join(root, p), "utf8");
const course = yaml.load(read("course.yml"));
const prefix = process.env.COURSE_PATH_PREFIX ?? course.path_prefix;
const refs = yaml.load(read("references/references.yml"));
const url = p => prefix.replace(/\/$/, "") + "/" + p.replace(/^\//, "");
const md = new MarkdownIt({html:true, linkify:true}).use(anchor).use(texmath, {engine:katex, delimiters:"dollars", katexOptions:{throwOnError:true}});
const bibliography = require("./citations.cjs")(md, refs);
// Reveal interprets nested sections as vertical slides. Math must use div wrappers.
for (const name of ["math_block", "math_block_eqno"]) {
  const renderMath = md.renderer.rules[name];
  if (renderMath) md.renderer.rules[name] = (...args) => renderMath(...args)
    .replace(/<section(?=[ >])/g, "<div").replace(/<\/section>/g, "</div>");
}
// Keep Markdown links readable in the repository and resolve them to site routes.
function render(source, citations, citationBase = "") {
  const numbers = citations || new Map();
  const html = md.render(source, {citations:numbers, citationBase}) + (citations ? "" : bibliography(numbers));
  return html.replace(/href="(?:\.\.\/)+modules\/([a-z0-9-]+)\/(notes|slides)\.md"/g,
    (_, id, kind) => 'href="' + url('/' + (kind === 'notes' ? 'notes' : 'lectures') + '/' + id + '/') + '"')
    .replace(/href="(?:\.\.\/)+practices\/([a-z0-9-]+)\/README\.md"/g,
      (_, id) => 'href="' + url('/practices/' + id + '/') + '"')
    .replace(/href="(?:\.\.\/)+site\/content\/(notation|controller-card|syllabus)\.md"/g,
      (_, id) => 'href="' + url('/' + id + '/') + '"')
    .replaceAll('href="' + course.site_url.replace(/\/$/, '') + '/', 'href="' + url('/'));
}
function renderModule(source, id, citations, citationBase) {
  return render(source, citations, citationBase)
    .replace(/(<h[23] id=")([^"]+)"/g,
      (_, opening, id) => opening + md.utils.escapeHtml(decodeURIComponent(id)) + '"')
    .replace(/(src|href)="images\/([^"<>]+)"/g,
    (_, attribute, file) => attribute + '="' + url('/assets/lectures/' + id + '/' + file) + '"');
}
const modules = fs.readdirSync(path.join(root,"modules"), {withFileTypes:true})
 .filter(e => e.isDirectory() && fs.existsSync(path.join(root,"modules",e.name,"module.yml")))
 .map(e => {
   const m = yaml.load(read("modules/" + e.name + "/module.yml"));
   if (m.id !== e.name) throw new Error("Module ID/directory mismatch: " + e.name);
   for (const id of m.references) if (!refs[id]) throw new Error("Unknown reference " + id);
   const source = read("modules/"+e.name+"/notes.md");
   const extracts = [];
   const presentation = /<!-- present -->([\s\S]*?)<!-- end present -->(?:\s*<!-- discuss -->([\s\S]*?)<!-- end discuss -->)?/g;
   const chapter = source.replace(presentation, (_, excerpt, discussion = "") => {
     extracts.push({excerpt, discussion});
     return [excerpt, discussion.trim()].join('\n\n') + '\n\n';
   });
   const numbers = new Map();
   const notes = renderModule(chapter, e.name, numbers);
   const noteUrl = url('/notes/' + e.name + '/');
   const slides = extracts.map(({excerpt, discussion}) => ({
     content: renderModule(excerpt.trim(), e.name, numbers, noteUrl)
       .replace(/<a href="((?:\.\.\/)+experiments\/[^"]+)"/g, '<a data-preview-link href="$1"')
       .replace(/<section(?=[ >])/g, '<div').replace(/<\/section>/g, '</div>'),
     speakerNotes: renderModule(discussion.trim(), e.name, numbers, noteUrl)
   }));
   const cited = [...numbers].map(([id, number]) => ({id, number, ...refs[id]}));
   const sections = [];
   for (const [,level,id,heading] of notes.matchAll(/<h([23]) id="([^"]+)"[^>]*>(.*?)<\/h[23]>/g)) {
     const entry = {id:md.utils.unescapeAll(id), title:heading.replace(/<[^>]*>/g, ''), children:[]};
     if (level === '2') sections.push(entry);
     else if (sections.length) sections[sections.length - 1].children.push(entry);
   }
   const firstHeading = notes.indexOf('<h2');
   const introduction = firstHeading > 0 ? notes.slice(0, firstHeading) : '';
   const body = firstHeading > 0 ? notes.slice(firstHeading) : notes;
   return {...m, notes, introduction, body, sections,
     slides, bibliography:bibliography(numbers), cited,
     furtherReading:m.references.filter(id => !numbers.has(id)).map(id => refs[id]),
     reading:m.references.map(id => ({id,...refs[id]})),
     notes_url:"/notes/"+e.name+"/", slides_url:"/lectures/"+e.name+"/"};
 }).sort((a,b) => a.number-b.number);
const lectureRedirects = modules.flatMap(m => (m.aliases || []).flatMap(alias => [
  {from:'/notes/' + alias + '/', to:m.notes_url, title:m.title},
  {from:'/lectures/' + alias + '/', to:m.slides_url, title:m.title}
]));
// Practice READMEs are also read directly in the repository. Map their shared
// setup links to the site route while keeping notebook downloads relative.
function renderPractice(source, practiceId) {
  return render(source)
    .replace(/<p>(<img src="data:image\/svg\+xml;base64,[^"]+"[^>]*>)<\/p>/g,
      (_, img) => `<figure class="lecture-figure">${img}</figure>`)
    .replace(/(<h[23] id=")([^"]+)"/g, (_, start, id) =>
      start + decodeURIComponent(id).replace(/[.,:–]/g, '') + '"')
    .replace(/href="\.\.\/(p[0-9]{2}-[a-z0-9-]+)\/README\.md"/g,
      (_, id) => 'href="' + url('/practices/' + id + '/') + '"')
    .replace(/href="\.\.\/README\.md(?:#([^"]+))?"/g, (_, fragment) => {
    const anchor = fragment === "rendering-and-robot-downloads" ? "#rendering-and-verification" : "";
    return 'href="' + url("/setup/") + anchor + '"';
  });
}
// Publish the selected notebook's saved results as individual media files so
// readers can scroll the text and play a clip without downloading every video.
const notebookAssets = new Map();
function notebookResults(cell, assetPrefix) {
  const escape = md.utils.escapeHtml;
  const join = value => Array.isArray(value) ? value.join('') : value;
  return (cell.outputs || []).map((output, index) => {
    if (output.output_type === 'stream') {
      return '<pre class="notebook-result">' + escape(join(output.text)) + '</pre>';
    }
    const data = output.data || {};
    const video = data['video/mp4'];
    const encoded = video || data['image/png'];
    if (!encoded) return '';
    const filename = assetPrefix + '-' + index + (video ? '.mp4' : '.png');
    notebookAssets.set(filename, Buffer.from(join(encoded), 'base64'));
    const src = escape(url('/' + filename));
    const caption = escape(output.metadata?.course_caption || '');
    if (!video) return '<img loading="lazy" src="' + src + '" alt="Figure from the preceding notebook cell">';
    return '<figure class="notebook-replay"><figcaption>' + caption + '</figcaption>' +
      '<video controls playsinline preload="metadata" aria-label="' +
      caption + '" src="' + src + '"></video></figure>';
  }).join('\n\n');
}

function notebookSource(directory, entrypoint) {
  if (!entrypoint?.endsWith('.ipynb')) return '';
  const notebook = JSON.parse(read('practices/' + directory + '/' + entrypoint));
  const publish = notebook.metadata.course?.publish_outputs === true;
  return notebook.cells.slice(1).map((cell, index) => {
    if (cell.metadata?.tags?.includes("notebook-only")) return "";
    let source = Array.isArray(cell.source) ? cell.source.join('') : cell.source;
    if (cell.cell_type === 'code') {
      let code = '\n```python\n' + source + '\n```\n';
      if (publish && cell.metadata?.jupyter?.source_hidden) {
        code = '<details><summary>Plotting and video helpers</summary>\n\n' + code + '\n</details>';
      }
      if (!publish) return code;
      const assetPrefix = 'practices/' + directory + '/media/' + path.basename(entrypoint, '.ipynb') +
        '-' + (cell.id || index);
      return code + '\n\n' + notebookResults(cell, assetPrefix);
    }
    if (cell.cell_type !== 'markdown') return '';
    for (const [name, data] of Object.entries(cell.attachments || {})) {
      const svg = data['image/svg+xml'];
      if (svg) source = source.replace(/!\[([^\]]*)\]\(attachment:([^)]+)\)/g, (match, alt, filename) => {
        if (filename !== name) return match;
        // markdown-it intentionally rejects SVG data URLs in Markdown links.
        // Emit an inert <img> for this trusted notebook attachment instead.
        return '<figure class="lecture-figure"><img src="data:image/svg+xml;base64,' +
          md.utils.escapeHtml(svg) + '" alt="' + md.utils.escapeHtml(alt) + '"></figure>';
      });
    }
    const experiment = cell.metadata?.course_experiment;
    if (experiment) {
      const title = md.utils.escapeHtml(experiment.title);
      const task = encodeURIComponent(experiment.task);
      const src = url("/experiments/control/") + "?task=" + task + "&amp;embed=1";
      source += '\n\n<iframe allowfullscreen class="lecture-experiment" loading="lazy" height="620" title="' +
        title + '" src="' + src + '"></iframe>';
    }
    return source;
  }).join('\n\n');
}
const practices = fs.readdirSync(path.join(root,"practices"), {withFileTypes:true})
 .filter(e => e.isDirectory() && fs.existsSync(path.join(root,"practices",e.name,"practice.yml")))
 .map(e => {
   const metadata = yaml.load(read("practices/" + e.name + "/practice.yml"));
   return {...metadata,
     body:renderPractice(read("practices/" + e.name + "/README.md") + '\n\n' + [metadata.entrypoint, ...(metadata.notebooks || [])].map(file => notebookSource(e.name,file)).join('\n\n'), e.name),
     url:"/practices/" + e.name + "/"};
 }).sort((a,b) => a.id.localeCompare(b.id));
const practiceRedirects = practices.flatMap(p => (p.aliases || []).map(alias =>
  ({from:'/practices/' + alias + '/', to:p.url, title:p.title})));
const assessments = yaml.load(read("assessments/assessments.yml")).map(a => ({...a,body:render(read("assessments/"+a.id+".md"))}));
if (modules.length !== course.lectures) throw new Error("Lecture count differs from course.yml");
for (const m of modules) {
  if (!practices.some(p=>p.id===m.practice)) throw new Error("Missing practice for " + m.id);
  if (!m.outcomes.length || m.slides.length < 4) throw new Error("Incomplete module " + m.id);
}
module.exports = {course,prefix,refs,modules,lectureRedirects,practiceRedirects,practices,assessments,render,notebookAssets};
