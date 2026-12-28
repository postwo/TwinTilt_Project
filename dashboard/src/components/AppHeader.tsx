const PAGES = [
  { href: 'index.html', label: '라이브 트윈' },
  { href: 'index.html?source=sim', label: '시뮬레이션' },
  { href: 'replay.html', label: '실물 기록' },
  { href: 'history.html', label: '학습 기록' },
];

/** 모든 페이지가 함께 쓰는 머리글. */
export function AppHeader({ current }: { current: string }) {
  return (
    <header className="app-header">
      <div className="brand">
        <svg width="30" height="30" viewBox="0 0 30 30" aria-hidden="true">
          <rect x="5" y="9" width="20" height="14" rx="2" transform="rotate(-10 15 16)" fill="none" className="stroke-accent" strokeWidth="2" />
          <circle cx="20" cy="12" r="3" className="fill-ink" />
        </svg>
        <span className="brand-title">TwinTilt 디지털 트윈</span>
      </div>
      <nav className="segmented" aria-label="페이지">
        {PAGES.map((page) => (
          <a key={page.href} className="segment" href={page.href} aria-current={page.href === current ? 'page' : undefined}>
            {page.label}
          </a>
        ))}
      </nav>
    </header>
  );
}
