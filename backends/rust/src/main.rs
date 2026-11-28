use std::process::ExitCode;

// TODO(L5-04): Implement the Python CLI's fixed-step report and compare both backends.
fn main() -> ExitCode {
    eprintln!("The Rust backend is a scaffold. Run the simulator with uv run python -m sim.");
    ExitCode::FAILURE
}
