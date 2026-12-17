import type { ComponentType } from 'react';
import type { PanelProps } from '../panels/types';
import { DevicesPanel } from '../panels/DevicesPanel';
import { DiagnosticsPanel } from '../panels/DiagnosticsPanel';
import { InspectorPanel } from '../panels/InspectorPanel';
import { IntelligencePanel } from '../panels/IntelligencePanel';
import { MapPanel } from '../panels/MapPanel';
import { PlotPanel } from '../panels/PlotPanel';
import { ThreeDPanel } from '../panels/ThreeDPanel';

export type PanelId = '3d' | 'map' | 'plot' | 'inspector' | 'diagnostics' | 'devices' | 'intelligence';

export const PANELS: Record<PanelId, { title: string; component: ComponentType<PanelProps> }> = {
  '3d': { title: '3D', component: ThreeDPanel },
  map: { title: 'Map (GPS)', component: MapPanel },
  plot: { title: 'Plot', component: PlotPanel },
  inspector: { title: 'Raw Messages', component: InspectorPanel },
  diagnostics: { title: 'Diagnostics', component: DiagnosticsPanel },
  devices: { title: 'Devices', component: DevicesPanel },
  intelligence: { title: 'Intelligence', component: IntelligencePanel },
};

export const PANEL_IDS = Object.keys(PANELS) as PanelId[];
