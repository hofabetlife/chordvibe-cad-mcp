//! Stdio transport loop for local MCP communication (Claude Desktop, Antigravity, Cursor).

use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};

use crate::protocol::handle_message;
use crate::state::SharedState;

/// Runs the standard input/output (stdio) MCP JSON-RPC loop.
///
/// Reads newline-delimited JSON-RPC requests from `stdin` and writes JSON-RPC
/// responses to `stdout` with an immediate flush.
///
/// Note: All tracing and diagnostics must route strictly to `stderr`.
pub async fn run_stdio(state: SharedState) -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let stdin = tokio::io::stdin();
    let stdout = tokio::io::stdout();

    let mut reader = BufReader::new(stdin);
    let mut writer = stdout;
    let (resp_tx, mut resp_rx) = tokio::sync::mpsc::unbounded_channel::<String>();

    let writer_handle = tokio::spawn(async move {
        while let Some(serialized) = resp_rx.recv().await {
            writer.write_all(serialized.as_bytes()).await?;
            writer.write_all(b"\n").await?;
            writer.flush().await?;
        }
        Ok::<(), std::io::Error>(())
    });

    let mut line = String::new();

    while reader.read_line(&mut line).await? > 0 {
        let trimmed = line.trim().to_string();
        line.clear();
        if trimmed.is_empty() {
            continue;
        }
        tracing::debug!("stdio received: {}", trimmed);

        let state_req = state.clone();
        let tx_req = resp_tx.clone();
        tokio::spawn(async move {
            if let Some(resp) = handle_message(&trimmed, &state_req).await {
                match serde_json::to_string(&resp) {
                    Ok(serialized) => {
                        let _ = tx_req.send(serialized);
                    }
                    Err(e) => {
                        tracing::error!("Failed to serialize stdio JSON-RPC response: {e}");
                    }
                }
            }
        });
    }

    drop(resp_tx);
    match writer_handle.await {
        Ok(res) => res?,
        Err(e) => {
            return Err(std::io::Error::other(format!(
                "stdio writer task failed: {e}"
            ))
            .into());
        }
    }

    Ok(())
}
