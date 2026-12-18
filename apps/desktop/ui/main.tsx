import React from "react";
import ReactDOM from "react-dom/client";
import App from "./App";
import "./styles.css";
import "./theme.css";
import "./scifi.css";
import "./dash.css";
import "./touch.css";
import "./ios.css";
import { isIOS } from "./platform";

if (isIOS) document.documentElement.classList.add("ios");

ReactDOM.createRoot(document.getElementById("root")!).render(
  <React.StrictMode>
    <App />
  </React.StrictMode>,
);
