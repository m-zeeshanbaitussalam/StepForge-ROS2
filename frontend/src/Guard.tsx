import { Component, type ReactNode } from "react";

/** A drawing error must not leave a blank page: the project itself is safe on the server. */
export class Guard extends Component<{ children: ReactNode }, { error: Error | null }> {
  state = { error: null as Error | null };
  static getDerivedStateFromError(error: Error) { return { error }; }
  render() {
    if (!this.state.error) return this.props.children;
    return (
      <main className="landing"><div className="landing-inner">
        <h1>Something went wrong</h1>
        <p className="lead">The page stopped, but your project is saved. Reload to continue.</p>
        <p className="error-box">{this.state.error.message}</p>
        <div className="landing-row"><button className="primary" onClick={() => location.reload()}>Reload</button></div>
      </div></main>
    );
  }
}
