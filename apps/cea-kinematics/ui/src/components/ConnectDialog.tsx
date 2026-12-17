import { useState } from 'react';

export interface ConnectSettings {
  url: string;
  token: string;
}

export const DEFAULT_URL = 'ws://127.0.0.1:8765/';

/** Accepts only loopback ws:// URLs: the Studio server binds loopback and has no TLS. */
export function validateUrl(u: string): string | null {
  try {
    const url = new URL(u);
    if (url.protocol !== 'ws:') return 'Use a ws:// URL (the Studio server has no TLS).';
    if (url.hostname !== '127.0.0.1' && url.hostname !== 'localhost') return 'Only 127.0.0.1 / localhost are allowed.';
    return null;
  } catch {
    return 'Not a valid URL.';
  }
}

export function ConnectDialog({ initial, error, onConnect, onCancel }: {
  initial: ConnectSettings;
  error?: string;
  onConnect: (s: ConnectSettings) => void;
  onCancel: () => void;
}) {
  const [url, setUrl] = useState(initial.url);
  const [token, setToken] = useState(initial.token);
  const problem = validateUrl(url) ?? (token.trim() === '' ? 'A token is required.' : null);
  return (
    <div className="overlay" role="dialog" aria-modal aria-label="Connect to Studio server">
      <form
        className="dialog"
        onSubmit={(e) => {
          e.preventDefault();
          if (!problem) onConnect({ url, token: token.trim() });
        }}
      >
        <h2>Connect to a Studio server</h2>
        <p className="dim">
          Start <code>cea-studio-server</code>; it prints a viewer and an operator token. Tokens are kept for this tab only.
        </p>
        <label>
          Server URL
          <input value={url} onChange={(e) => setUrl(e.target.value)} spellCheck={false} />
        </label>
        <label>
          Token
          <input type="password" value={token} onChange={(e) => setToken(e.target.value)} autoComplete="off" spellCheck={false} />
        </label>
        {(error || problem) && <div className="alert alert-error">{error || problem}</div>}
        <div className="actions">
          <button type="button" onClick={onCancel}>Cancel</button>
          <button type="submit" disabled={!!problem}>Connect</button>
        </div>
      </form>
    </div>
  );
}
