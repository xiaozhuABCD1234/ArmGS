import { createRoot } from "react-dom/client";

import App from "./app/App";
import { initI18n } from "@lichtblick/suite-base/i18n";
import { loadState } from "./app/state";

async function main(): Promise<void> {
  await initI18n();
  const root = document.getElementById("root");
  if (!root) {
    throw new Error("缺少 #root 挂载点");
  }
  createRoot(root).render(<App initialState={loadState()} />);
}

void main();
