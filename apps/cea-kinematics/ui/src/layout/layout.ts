import { Actions, DockLocation, Model, type IJsonModel, type TabNode } from 'flexlayout-react';
import { PANELS, type PanelId } from './panels';

const tab = (id: PanelId) => ({ type: 'tab', name: PANELS[id].title, component: id, id: `tab-${id}`, enableClose: true });

/**
 * Default arrangement: diagnostics | plot above, raw messages | 3D below.
 */
export const DEFAULT_LAYOUT: IJsonModel = {
  // No tab strips: panels are edge to edge and are shown/hidden from the toolbar menu. flexlayout rows
  // alternate orientation per nesting level (root horizontal > column > rows).
  global: { tabEnableClose: false, tabSetEnableTabStrip: false, tabSetEnableMaximize: false, splitterSize: 2, tabSetMinWidth: 120, tabSetMinHeight: 80 },
  layout: {
    type: 'row',
    children: [
      {
        type: 'row', // vertical stack: upper row over lower row
        weight: 100,
        children: [
          {
            type: 'row', // upper row: diagnostics | plot
            weight: 42,
            children: [
              { type: 'tabset', weight: 50, children: [tab('diagnostics')] },
              { type: 'tabset', weight: 50, children: [tab('plot')] },
            ],
          },
          {
            type: 'row', // lower row: raw messages (37 %) | 3D (63 %)
            weight: 58,
            children: [
              { type: 'tabset', weight: 37, children: [tab('inspector')] },
              { type: 'tabset', weight: 63, children: [tab('3d')] },
            ],
          },
        ],
      },
    ],
  },
};

export const LAYOUT_STORAGE_KEY = 'cea-studio.layout.v3';

export function loadModel(storage: Pick<Storage, 'getItem'> | null = safeStorage()): Model {
  try {
    const raw = storage?.getItem(LAYOUT_STORAGE_KEY);
    if (raw) {
      const parsed = JSON.parse(raw) as IJsonModel;
      if (isValidLayout(parsed)) return Model.fromJson(parsed);
    }
  } catch {
    /* corrupt or unavailable storage: fall back to the default */
  }
  return Model.fromJson(DEFAULT_LAYOUT);
}

/** Accepts only layouts made of rows/tabsets/tabs that reference panels this build has. */
export function isValidLayout(j: unknown): j is IJsonModel {
  if (typeof j !== 'object' || j === null || !('layout' in j)) return false;
  const walk = (n: unknown, depth: number): boolean => {
    if (typeof n !== 'object' || n === null || depth > 12) return false;
    const o = n as { type?: string; component?: string; children?: unknown };
    if (o.type === 'tab') return typeof o.component === 'string' && o.component in PANELS;
    if (o.type !== 'row' && o.type !== 'tabset') return false;
    return Array.isArray(o.children) && o.children.length > 0 && o.children.every((c) => walk(c, depth + 1));
  };
  const root = (j as { layout: unknown }).layout as { type?: string } | null;
  return root !== null && typeof root === 'object' && root.type === 'row' && walk(root, 0);
}

export function saveModel(model: Model, storage: Pick<Storage, 'setItem'> | null = safeStorage()): void {
  try {
    storage?.setItem(LAYOUT_STORAGE_KEY, JSON.stringify(model.toJson()));
  } catch {
    /* quota or privacy mode: layout simply is not persisted */
  }
}

function safeStorage(): Storage | null {
  try {
    return typeof localStorage === 'undefined' ? null : localStorage;
  } catch {
    return null;
  }
}

export function findPanel(model: Model, id: PanelId): TabNode | undefined {
  let found: TabNode | undefined;
  model.visitNodes((n) => {
    if (n.getType() === 'tab' && (n as TabNode).getComponent() === id) found = n as TabNode;
  });
  return found;
}

export function isVisible(model: Model, id: PanelId): boolean {
  return findPanel(model, id) !== undefined;
}

/** Shows a hidden panel (in the active tab set) or hides a visible one. */
export function togglePanel(model: Model, id: PanelId): void {
  const existing = findPanel(model, id);
  if (existing) {
    model.doAction(Actions.deleteTab(existing.getId()));
    return;
  }
  // A new panel gets its own tab set at the right edge of the workspace (tab strips are off).
  model.doAction(Actions.addNode({ type: 'tab', name: PANELS[id].title, component: id, id: `tab-${id}-${Date.now()}` }, model.getRoot().getId(), DockLocation.RIGHT, -1, true));
}
