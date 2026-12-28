import type { Cad, Issue, Model, State } from "./types";

async function call<T>(path: string, method = "GET", body?: unknown): Promise<T> {
  let reply: Response;
  try {
    reply = await fetch(`/api${path}`, {
      method, headers: body ? { "Content-Type": "application/json" } : undefined,
      body: body ? JSON.stringify(body) : undefined,
    });
  } catch {
    throw new Error("The converter is not answering. Check that it is still running.");
  }
  if (!reply.ok) throw new Error(await reason(reply));
  return reply.json();
}

async function reason(reply: Response): Promise<string> {
  try {
    const detail = (await reply.json()).detail;
    if (typeof detail === "string") return detail;
  } catch { /* not JSON */ }
  return `The server refused the request (${reply.status}).`;
}

/** Hand a file to the browser's download list. */
export function saveAs(data: Blob, name: string): string {
  const url = URL.createObjectURL(data);
  const anchor = document.createElement("a");
  anchor.href = url;
  anchor.download = name;
  anchor.click();
  setTimeout(() => URL.revokeObjectURL(url), 10000);
  return name;
}

export interface Status { state: "processing" | "ready" | "error"; progress: number; message: string }
export interface Recent { id: string; name: string; created: number }

export const api = {
  recent: () => call<Recent[]>("/projects"),
  sample: () => call<{ id: string }>("/sample", "POST"),
  status: (id: string) => call<Status>(`/projects/${id}/status`),
  remove: (id: string) => call(`/projects/${id}`, "DELETE"),
  state: (id: string) => call<State>(`/projects/${id}`),
  cad: (id: string) => call<Cad>(`/projects/${id}/parts`),
  geometry: async (id: string) => {
    const reply = await fetch(`/api/projects/${id}/geometry`);
    if (!reply.ok) throw new Error(await reason(reply));
    return reply.arrayBuffer();
  },
  mesh: async (id: string, file: string) => {
    const reply = await fetch(`/api/projects/${id}/meshes/${encodeURIComponent(file)}`);
    if (!reply.ok) throw new Error(await reason(reply));
    return reply.arrayBuffer();
  },
  update: (id: string, model: Model) => call<State>(`/projects/${id}/model`, "PUT", model),
  restore: (id: string, model: Model) => call<State>(`/projects/${id}/restore`, "PUT", model),
  operate: (id: string, name: string, args: object) =>
    call<State>(`/projects/${id}/operations`, "POST", { name, arguments: args }),
  validate: (id: string, text: string) => call<Issue[]>(`/projects/${id}/validate`, "POST", { text }),
  writeText: (id: string, text: string) => call<State>(`/projects/${id}/urdf`, "PUT", { text }),
  discardText: (id: string) => call<State>(`/projects/${id}/urdf`, "DELETE"),
  download: async (id: string) => {
    const reply = await fetch(`/api/projects/${id}/export`);
    if (!reply.ok) throw new Error(await reason(reply));
    const name = /filename="?([^";]+)/.exec(reply.headers.get("content-disposition") ?? "")?.[1] ?? "robot_description.zip";
    return saveAs(await reply.blob(), name);
  },
  /** XMLHttpRequest, because fetch cannot report upload progress. */
  upload: (file: File, quality: string, onProgress: (fraction: number) => void) => {
    const request = new XMLHttpRequest();
    const done = new Promise<{ id: string }>((resolve, reject) => {
      request.open("POST", `/api/projects?name=${encodeURIComponent(file.name)}&quality=${quality}`);
      request.setRequestHeader("Content-Type", "application/octet-stream");
      request.upload.onprogress = (e) => e.lengthComputable && onProgress(e.loaded / e.total);
      request.onerror = () => reject(new Error("The upload was interrupted. Check that the converter is still running."));
      request.onabort = () => reject(new Error("Upload cancelled."));
      request.onload = () => {
        let body: { id?: string; detail?: string } = {};
        try { body = JSON.parse(request.responseText); } catch { /* handled below */ }
        if (request.status === 200 && body.id) resolve({ id: body.id });
        else reject(new Error(body.detail ?? `The upload failed (${request.status}).`));
      };
      request.send(file);
    });
    return { done, cancel: () => request.abort() };
  },
};
