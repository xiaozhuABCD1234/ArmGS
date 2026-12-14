import { useEffect, useMemo, useState } from "react";

import AnalyticsProvider from "@lichtblick/suite-base/providers/AnalyticsProvider";
import PlayerManager from "@lichtblick/suite-base/components/PlayerManager";
import { IdbLayoutStorage } from "@lichtblick/suite-base/IdbLayoutStorage";
import AlertsContextProvider from "@lichtblick/suite-base/providers/AlertsContextProvider";
import AppParametersProvider from "@lichtblick/suite-base/providers/AppParametersProvider";
import { ColorSchemeThemeProvider } from "@lichtblick/suite-base/components/ColorSchemeThemeProvider";
import CssBaseline from "@lichtblick/suite-base/components/CssBaseline";
import CurrentLayoutProvider from "@lichtblick/suite-base/providers/CurrentLayoutProvider";
import EventsProvider from "@lichtblick/suite-base/providers/EventsProvider";
import ExtensionCatalogProvider from "@lichtblick/suite-base/providers/ExtensionCatalogProvider/ExtensionCatalogProvider";
import LayoutManagerProvider from "@lichtblick/suite-base/providers/LayoutManagerProvider";
import LayoutStorageContext from "@lichtblick/suite-base/context/LayoutStorageContext";
import AppConfigurationContext from "@lichtblick/suite-base/context/AppConfigurationContext";
import TimelineInteractionStateProvider from "@lichtblick/suite-base/providers/TimelineInteractionStateProvider";
import { StudioLogsSettingsProvider } from "@lichtblick/suite-base/providers/StudioLogsSettingsProvider";
import StudioToastProvider from "@lichtblick/suite-base/components/StudioToastProvider";
import UserProfileLocalStorageProvider from "@lichtblick/suite-base/providers/UserProfileLocalStorageProvider";
import WorkspaceContextProvider from "@lichtblick/suite-base/providers/WorkspaceContextProvider";
import { UserScriptStateProvider } from "@lichtblick/suite-base/context/UserScriptStateContext";

import { LocalStorageAppConfiguration } from "./configuration";
import { playerSources } from "../dataSources";
import type { AppState } from "./state";
import { saveState } from "./state";
import Workspace from "./Workspace";

const emptyParameters = {};

export type AppProps = { initialState: AppState };

export default function App({ initialState }: AppProps): React.JSX.Element {
  const appConfiguration = useMemo(() => new LocalStorageAppConfiguration(), []);
  const layoutStorage = useMemo(() => new IdbLayoutStorage(), []);
  const loaders = useMemo(() => [], []);
  const [state, setState] = useState(initialState);

  useEffect(() => saveState(state), [state]);

  return (
    <AppConfigurationContext.Provider value={appConfiguration}>
      <AppParametersProvider appParameters={emptyParameters}>
        <ColorSchemeThemeProvider>
          <CssBaseline>
            <AnalyticsProvider>
              <UserProfileLocalStorageProvider>
                <LayoutStorageContext.Provider value={layoutStorage}>
                  <LayoutManagerProvider>
                    <CurrentLayoutProvider>
                      <AlertsContextProvider>
                        <StudioLogsSettingsProvider>
                          <StudioToastProvider>
                            <WorkspaceContextProvider>
                              <TimelineInteractionStateProvider>
                                <ExtensionCatalogProvider loaders={loaders}>
                                  <UserScriptStateProvider>
                                    <PlayerManager playerSources={playerSources}>
                                      <EventsProvider>
                                        <Workspace state={state} onChange={setState} />
                                      </EventsProvider>
                                    </PlayerManager>
                                  </UserScriptStateProvider>
                                </ExtensionCatalogProvider>
                              </TimelineInteractionStateProvider>
                            </WorkspaceContextProvider>
                          </StudioToastProvider>
                        </StudioLogsSettingsProvider>
                      </AlertsContextProvider>
                    </CurrentLayoutProvider>
                  </LayoutManagerProvider>
                </LayoutStorageContext.Provider>
              </UserProfileLocalStorageProvider>
            </AnalyticsProvider>
          </CssBaseline>
        </ColorSchemeThemeProvider>
      </AppParametersProvider>
    </AppConfigurationContext.Provider>
  );
}
