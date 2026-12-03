(() => {
  const query = document.querySelector('#paper-query');
  const toolbar = document.querySelector('.toolbar');
  const filters = Array.from(document.querySelectorAll('button[data-filter]'));
  const issues = Array.from(document.querySelectorAll('.issue'), element => ({
    element,
    count: element.querySelector('[data-issue-count]'),
    papers: Array.from(element.querySelectorAll('.paper-card'), card => ({
      card,
      topic: card.dataset.topic,
      searchText: card.textContent.replace(/\s+/g, ' ').toLocaleLowerCase(),
    })),
  }));
  const count = document.querySelector('#result-count');
  const noResults = document.querySelector('#no-results');
  const archive = document.querySelector('#date-archive');
  const panel = document.querySelector('.archive-panel');
  let topic = 'all';

  function update() {
    const words = query.value.trim().toLocaleLowerCase().split(/\s+/).filter(Boolean);
    const filtering = topic !== 'all' || words.length > 0;
    let matches = 0;

    for (const issue of issues) {
      let visible = 0;
      for (const { card, topic: paperTopic, searchText } of issue.papers) {
        const found = (topic === 'all' || topic === paperTopic) &&
          words.every(word => searchText.includes(word));
        card.hidden = !found;
        if (found) visible += 1;
      }
      issue.element.hidden = filtering && visible === 0;
      issue.count.textContent = visible;
      matches += visible;
    }

    for (const button of filters) {
      button.setAttribute('aria-pressed', button.dataset.filter === topic);
    }
    count.textContent = `${matches} 篇文献`;
    noResults.hidden = !filtering || matches > 0;
  }

  function reset() {
    query.value = '';
    topic = 'all';
    update();
  }

  function revealAnchor(anchor) {
    const target = document.getElementById(anchor.slice(1));
    if (target?.closest('[hidden]')) reset();
    return target;
  }

  toolbar.addEventListener('click', event => {
    const button = event.target.closest('button[data-filter]');
    if (!button) return;
    topic = button.dataset.filter;
    update();
  });
  query.addEventListener('input', update);
  document.querySelector('#clear-filters').addEventListener('click', () => {
    reset();
    query.focus();
  });
  function followDateLink(event) {
    const link = event.target.closest('a[href^="#day-"]');
    if (link) revealAnchor(link.hash);
  }

  archive.addEventListener('click', followDateLink);
  document.querySelector('.hero-latest').addEventListener('click', followDateLink);
  window.addEventListener('hashchange', () => {
    const target = revealAnchor(location.hash);
    target?.scrollIntoView();
  });

  if (matchMedia('(max-width: 760px)').matches) panel.open = false;
  update();
  toolbar.hidden = false;
})();
