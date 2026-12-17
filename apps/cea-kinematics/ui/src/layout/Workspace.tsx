import { Layout, type Model, type TabNode } from 'flexlayout-react';
import 'flexlayout-react/style/dark.css';
import { PANELS, type PanelId } from './panels';
import { saveModel } from './layout';

/** Renders the dockable, resizable panel workspace; every model change is persisted. */
export function Workspace({ model }: { model: Model }) {
  const factory = (node: TabNode) => {
    const entry = PANELS[node.getComponent() as PanelId];
    if (!entry) return <div className="empty">Unknown panel “{node.getComponent()}”.</div>;
    const Panel = entry.component;
    return <Panel node={node} />;
  };
  return (
    <div className="workspace">
      <Layout model={model} factory={factory} onModelChange={(m) => saveModel(m)} />
    </div>
  );
}
