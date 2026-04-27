import type { ValidationIssue } from '../types/track';

interface ErrorPanelProps {
  issues: ValidationIssue[];
  onSelectIssue: (issue: ValidationIssue) => void;
}

export function ErrorPanel(props: ErrorPanelProps) {
  const { issues, onSelectIssue } = props;

  return (
    <section className="panel error-panel">
      <h2>校验结果</h2>
      {issues.length === 0 ? (
        <p className="success-text">当前 JSON 通过基础校验。</p>
      ) : (
        <ul className="issue-list">
          {issues.map((issue) => (
            <li key={issue.id} className={`issue issue--${issue.severity}`}>
              <button onClick={() => onSelectIssue(issue)}>
                <strong>{issue.path}</strong>
                <span>{issue.message}</span>
              </button>
            </li>
          ))}
        </ul>
      )}
    </section>
  );
}
