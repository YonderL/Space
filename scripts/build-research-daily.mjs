import { readFile, readdir, writeFile } from 'node:fs/promises';

const directory = new URL('../research-daily/entries/', import.meta.url);
const template = new URL('../research-daily/page.html', import.meta.url);
const output = new URL('../public/research-daily.html', import.meta.url);
const topics = new Map([
  ['vision-4d', '4D 视觉基础模型'],
  ['embodied-rsi', '具身 RSI'],
  ['agentic-wam', 'Agentic WAM'],
  ['robot-use-agent', 'RUA（Robot-Use Agent）'],
]);
const datePattern = /^\d{4}-\d{2}-\d{2}$/;
const symbols = { '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' };

function html(text) {
  return text.replace(/[&<>"']/g, (character) => symbols[character]);
}

function validDate(value) {
  if (typeof value !== 'string' || !datePattern.test(value)) return false;
  const date = new Date(value + 'T00:00:00Z');
  return !Number.isNaN(date.getTime()) && date.toISOString().slice(0, 10) === value;
}

function isText(value) {
  return typeof value === 'string' && value.trim().length > 0;
}

function validLink(value) {
  if (!isText(value)) return false;
  try {
    return new URL(value).protocol === 'https:';
  } catch {
    return false;
  }
}

function validateIssue(issue, file) {
  if (!issue || !validDate(issue.date) || issue.date + '.json' !== file) {
    throw new Error('date must be a valid date matching the file name');
  }
  if (!Array.isArray(issue.papers)) throw new Error('papers must be an array');
  if ((issue.note !== undefined || issue.papers.length === 0) && !isText(issue.note)) {
    throw new Error('note must be text, and is required for an empty issue');
  }

  const ids = new Set();
  for (const [index, paper] of issue.papers.entries()) {
    const fail = (message) => { throw new Error(`papers[${index}] ${message}`); };
    if (!paper || !isText(paper.id) || !/^[a-z0-9]+(?:-[a-z0-9]+)*$/.test(paper.id) || ids.has(paper.id)) {
      fail('needs a unique, lower-case, hyphenated id');
    }
    ids.add(paper.id);
    if (!topics.has(paper.topic)) fail('has an unknown topic');
    if (![paper.title, paper.status, paper.summary].every(isText)) fail('needs title, status and summary text');
    if (!validDate(paper.published)) fail('needs a valid published date');
    if (!validLink(paper.url)) fail('needs an HTTPS url');
    if (paper.pdf !== undefined && !validLink(paper.pdf)) fail('pdf must be an HTTPS URL');
    if (paper.tags !== undefined && (!Array.isArray(paper.tags) || !paper.tags.every(isText))) {
      fail('tags must be an array of non-empty strings');
    }
  }
}

function time(date) {
  return `<time datetime="${date}">${date.replaceAll('-', '.')}</time>`;
}

function renderPaper(paper, date) {
  const tags = paper.tags?.length
    ? `<ul class="paper-tags" aria-label="关键词">${paper.tags.map(tag => `<li>${html(tag)}</li>`).join('')}</ul>`
    : '';
  const pdf = paper.pdf
    ? `<a class="paper-link secondary" href="${html(paper.pdf)}" target="_blank" rel="noopener noreferrer">PDF</a>`
    : '';

  return `<article class="paper-card" id="paper-${date}-${paper.id}" data-topic="${paper.topic}">
  <div class="paper-meta">
    <span class="topic-label">${topics.get(paper.topic)}</span>
    <span>${time(paper.published)}</span>
    <span>${html(paper.status)}</span>
  </div>
  <h3 lang="en">${html(paper.title)}</h3>
  <p class="paper-summary">${html(paper.summary)}</p>
  <div class="paper-footer">
    ${tags}
    <div class="paper-links">
      <a class="paper-link primary" href="${html(paper.url)}" target="_blank" rel="noopener noreferrer">论文原文 <span aria-hidden="true">↗</span></a>
      ${pdf}
    </div>
  </div>
</article>`;
}

function renderIssue(issue, index) {
  const note = issue.note ? `<p class="issue-note">${html(issue.note)}</p>` : '';
  const latest = index === 0 ? '<span class="latest-label">最新一期</span>' : '';
  return `<section class="issue" id="day-${issue.date}" aria-labelledby="title-${issue.date}">
  <header class="issue-header">
    <div>
      <div class="issue-title"><h2 id="title-${issue.date}">${time(issue.date)}</h2>${latest}</div>
      ${note}
    </div>
    <span class="issue-count"><span data-issue-count>${issue.papers.length}</span> 篇</span>
  </header>
  <div class="paper-list">${issue.papers.map(paper => renderPaper(paper, issue.date)).join('\n')}</div>
</section>`;
}

function renderArchive(issues) {
  const grouped = new Map();
  for (const issue of issues) {
    const month = issue.date.slice(0, 7);
    if (!grouped.has(month)) grouped.set(month, []);
    grouped.get(month).push(issue);
  }
  return [...grouped].map(([month, dates]) => {
    const [year, number] = month.split('-');
    const items = dates.map(({ date, papers }) => `<li><a href="#day-${date}">${time(date)}<span>${papers.length} 篇</span></a></li>`);
    return `<div class="archive-month"><p>${year} 年 ${Number(number)} 月</p><ul>${items.join('')}</ul></div>`;
  }).join('\n');
}

async function readIssue(file) {
  try {
    const issue = JSON.parse(await readFile(new URL(file, directory), 'utf8'));
    validateIssue(issue, file);
    return issue;
  } catch (error) {
    throw new Error(`research-daily/entries/${file}: ${error.message}`);
  }
}

const files = (await readdir(directory))
  .filter(file => file.endsWith('.json'))
  .sort()
  .reverse();
if (files.length === 0) throw new Error('research-daily/entries/ needs at least one dated JSON file');

const issues = await Promise.all(files.map(readIssue));
const [latest] = issues;
const total = issues.reduce((count, issue) => count + issue.papers.length, 0);
const fragments = {
  latest: `<a class="hero-latest" href="#day-${latest.date}">
    <span>最新一期</span>
    <strong>${time(latest.date)}</strong>
    <span>查看日报 <span aria-hidden="true">↘</span></span>
  </a>`,
  topics: [...topics].map(([id, label]) => `<button type="button" data-filter="${id}" aria-pressed="false">${label}</button>`).join('\n'),
  archive: renderArchive(issues),
  issues: issues.map(renderIssue).join('\n'),
};

const layout = await readFile(template, 'utf8');
for (const marker of Object.keys(fragments)) {
  if (!layout.includes(`<!-- ${marker} -->`)) throw new Error(`Missing template marker: ${marker}`);
}
await writeFile(output, layout.replace(/<!-- (latest|topics|archive|issues) -->/g, (_, key) => fragments[key]));
console.log(`Research daily: ${issues.length} issue(s), ${total} paper(s).`);
