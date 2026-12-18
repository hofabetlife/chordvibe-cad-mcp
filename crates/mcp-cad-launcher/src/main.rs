#![cfg_attr(windows, windows_subsystem = "windows")]

use std::env;
use std::fs::{self, OpenOptions};
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::thread;
use std::time::{Duration, Instant};

const DEFAULT_PORT: u16 = 3000;
const FALLBACK_PORT_END: u16 = 3010;
const STUDIO_WINDOW_TITLE_FRAGMENT: &str = "MCP-CAD Studio";
const MUTEX_NAME: &str = "Local\\MCP-CAD-Studio-Launcher-v1";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PortState {
    Free,
    StudioReady,
    OccupiedByOther,
}

struct LaunchConfig {
    preferred_port: u16,
    production_mode: bool,
}

fn parse_args() -> LaunchConfig {
    let mut preferred_port = env::var("PORT")
        .ok()
        .and_then(|v| v.trim().parse::<u16>().ok())
        .filter(|&p| p > 0)
        .unwrap_or(DEFAULT_PORT);
    let mut production_mode = env::var("NODE_ENV")
        .map(|v| v.eq_ignore_ascii_case("production"))
        .unwrap_or(false);

    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--prod" | "--production" => production_mode = true,
            "--port" => {
                if let Some(val) = args.next() {
                    if let Ok(p) = val.trim().parse::<u16>() {
                        if p > 0 {
                            preferred_port = p;
                        }
                    }
                }
            }
            _ => {}
        }
    }

    LaunchConfig {
        preferred_port,
        production_mode,
    }
}

fn main() {
    let cfg = parse_args();
    if let Err(err) = run(cfg) {
        show_error("MCP-CAD Studio — Ошибка запуска", &err);
        std::process::exit(1);
    }
}

fn run(cfg: LaunchConfig) -> Result<(), String> {
    // 1. Single-instance mutex: if launcher is already active, focus existing Studio window and exit.
    let _instance_guard = match win::acquire_single_instance(MUTEX_NAME) {
        win::InstanceState::Primary(guard) => guard,
        win::InstanceState::AlreadyRunning => {
            for _ in 0..20 {
                if win::focus_window_by_title(STUDIO_WINDOW_TITLE_FRAGMENT) {
                    return Ok(());
                }
                thread::sleep(Duration::from_millis(200));
            }
            return Ok(());
        }
    };

    // 2. Locate workspace root containing package.json + server.ts
    let root = find_workspace_root().ok_or_else(|| {
        "Не найдена папка проекта MCP-CAD Studio (package.json + server.ts).\n\n\
         Оставьте MCP-CAD Studio.exe в корне папки 3D_MCP.\n\
         Для запуска с Рабочего стола создайте ярлык на этот файл."
            .to_string()
    })?;

    let live_dir = root.join(".mcp_live");
    let _ = fs::create_dir_all(&live_dir);
    let launcher_log = live_dir.join("studio-launcher.log");
    let server_log = live_dir.join("studio-server.log");
    log_line(
        &launcher_log,
        &format!("Starting launcher in {}", root.display()),
    );

    // 3. Determine whether Studio is already running externally or pick a free port
    let (port, need_spawn_server) = select_port(cfg.preferred_port)?;
    log_line(
        &launcher_log,
        &format!(
            "Selected port={} (need_spawn_server={})",
            port, need_spawn_server
        ),
    );

    // 4. Start backend Node/Vite + Rust CAD daemon inside a KILL_ON_JOB_CLOSE Job Object
    let mut _job_guard: Option<win::JobObject> = None;
    let mut server_child: Option<Child> = None;

    if need_spawn_server {
        let node_exe = match find_node_exe() {
            Some(p) => p,
            None => {
                let open_site = show_yes_no(
                    "MCP-CAD Studio — Требуется Node.js",
                    "Для запуска MCP-CAD Studio требуется Node.js (LTS), но он не найден в системе.\n\n\
                     Открыть страницу загрузки https://nodejs.org/ ?",
                );
                if open_site {
                    let _ = open_url_default("https://nodejs.org/");
                }
                return Ok(());
            }
        };

        let tsx_cli = root
            .join("node_modules")
            .join("tsx")
            .join("dist")
            .join("cli.mjs");
        if !tsx_cli.is_file() {
            log_line(
                &launcher_log,
                "node_modules/tsx not found; running npm install...",
            );
            run_npm_install(&root)?;
            if !tsx_cli.is_file() {
                return Err(
                    "После установки зависимостей не найден node_modules/tsx/dist/cli.mjs.\n\
                     Попробуйте выполнить `npm install` вручную в папке проекта."
                        .to_string(),
                );
            }
        }

        let job = win::JobObject::create_kill_on_close()
            .map_err(|e| format!("Не удалось создать Windows Job Object: {e}"))?;

        let stdout_file = OpenOptions::new()
            .create(true)
            .write(true)
            .truncate(true)
            .open(&server_log)
            .map_err(|e| format!("Не удалось открыть лог {}: {e}", server_log.display()))?;
        let stderr_file = stdout_file
            .try_clone()
            .map_err(|e| format!("Не удалось клонировать дескриптор лога: {e}"))?;

        let mut cmd = Command::new(&node_exe);
        cmd.current_dir(&root)
            .arg(&tsx_cli)
            .arg("server.ts")
            .env("PORT", port.to_string())
            .stdin(Stdio::null())
            .stdout(Stdio::from(stdout_file))
            .stderr(Stdio::from(stderr_file));

        if cfg.production_mode && root.join("dist").join("index.html").is_file() {
            cmd.env("NODE_ENV", "production");
        }

        win::configure_no_window(&mut cmd);

        log_line(
            &launcher_log,
            &format!("Spawning {} {}", node_exe.display(), tsx_cli.display()),
        );
        let mut child = cmd
            .spawn()
            .map_err(|e| format!("Не удалось запустить Node.js ({}): {e}", node_exe.display()))?;

        if let Err(e) = job.assign_child(&child) {
            let _ = child.kill();
            return Err(format!("Не удалось привязать сервер к Job Object: {e}"));
        }

        // Wait until /api/health responds (or detect early crash immediately)
        wait_for_server_ready(port, &mut child, &server_log, Duration::from_secs(45))?;
        log_line(&launcher_log, &format!("Server ready on port {port}"));

        _job_guard = Some(job);
        server_child = Some(child);
    }

    // 5. Launch Edge / Chrome in standalone desktop app mode and wait for window close
    let studio_url = format!("http://localhost:{port}/?bridge=live&view=studio");
    let profile_dir = resolve_browser_profile_dir();
    let _ = fs::create_dir_all(&profile_dir);

    if let Some(browser_exe) = find_app_browser() {
        log_line(
            &launcher_log,
            &format!("Launching app browser: {} -> {}", browser_exe.display(), studio_url),
        );
        let launch_started = Instant::now();
        let mut browser = Command::new(&browser_exe)
            .arg(format!("--app={studio_url}"))
            .arg("--window-size=1440,900")
            .arg(format!("--user-data-dir={}", profile_dir.display()))
            .arg("--no-first-run")
            .arg("--no-default-browser-check")
            .arg("--disable-background-mode")
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .map_err(|e| {
                format!(
                    "Не удалось запустить браузер ({}): {e}",
                    browser_exe.display()
                )
            })?;

        let _ = browser.wait();
        let elapsed = launch_started.elapsed();
        log_line(
            &launcher_log,
            &format!("Browser process exited after {:.2}s", elapsed.as_secs_f64()),
        );

        // Edge/Chrome may hand off to an already-running process of the same profile and exit fast.
        // If a visible "MCP-CAD Studio" window is present, keep the server alive until it closes.
        if elapsed < Duration::from_secs(3) {
            let mut saw_window = false;
            for _ in 0..25 {
                if win::has_visible_window_by_title(STUDIO_WINDOW_TITLE_FRAGMENT) {
                    saw_window = true;
                    break;
                }
                thread::sleep(Duration::from_millis(200));
            }
            if saw_window {
                log_line(
                    &launcher_log,
                    "Detected handed-off Studio window; waiting until window closes...",
                );
                while win::has_visible_window_by_title(STUDIO_WINDOW_TITLE_FRAGMENT) {
                    thread::sleep(Duration::from_millis(400));
                }
                log_line(&launcher_log, "Studio window closed.");
            }
        }
    } else {
        // Rare fallback if neither Edge nor Chrome is installed
        log_line(
            &launcher_log,
            "No Edge/Chrome found; falling back to default system browser",
        );
        open_url_default(&studio_url)?;
        show_info(
            "MCP-CAD Studio",
            &format!(
                "MCP-CAD Studio открыт в браузере по умолчанию:\n{studio_url}\n\n\
                 Нажмите OK в этом окне, когда закончите работу, чтобы остановить сервер."
            ),
        );
    }

    // 6. Clean shutdown: dropping _job_guard closes the Job Object handle,
    // which atomically terminates node + tsx + mcp-cad-server.exe with zero orphans.
    log_line(&launcher_log, "Shutting down backend server tree...");
    if let Some(mut child) = server_child.take() {
        let _ = child.kill();
        let _ = child.wait();
    }
    drop(_job_guard);
    log_line(&launcher_log, "Clean shutdown complete.");
    Ok(())
}

fn select_port(preferred: u16) -> Result<(u16, bool), String> {
    match probe_server_port(preferred) {
        PortState::Free => Ok((preferred, true)),
        PortState::StudioReady => Ok((preferred, false)),
        PortState::OccupiedByOther => {
            for candidate in (DEFAULT_PORT + 1)..=FALLBACK_PORT_END {
                if candidate == preferred {
                    continue;
                }
                match probe_server_port(candidate) {
                    PortState::Free => return Ok((candidate, true)),
                    PortState::StudioReady => return Ok((candidate, false)),
                    PortState::OccupiedByOther => continue,
                }
            }
            Err(format!(
                "Порт {preferred} (и запасные {}-{}) заняты другими программами.",
                DEFAULT_PORT + 1,
                FALLBACK_PORT_END
            ))
        }
    }
}

fn probe_server_port(port: u16) -> PortState {
    let addr: SocketAddr = ([127, 0, 0, 1], port).into();
    let Ok(mut stream) = TcpStream::connect_timeout(&addr, Duration::from_millis(250)) else {
        return PortState::Free;
    };
    let _ = stream.set_read_timeout(Some(Duration::from_millis(500)));
    let _ = stream.set_write_timeout(Some(Duration::from_millis(500)));

    let req = format!(
        "GET /api/health HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nConnection: close\r\n\r\n"
    );
    if stream.write_all(req.as_bytes()).is_err() {
        return PortState::OccupiedByOther;
    }

    let mut buf = [0u8; 2048];
    let n = stream.read(&mut buf).unwrap_or(0);
    let response = String::from_utf8_lossy(&buf[..n]);
    if response.starts_with("HTTP/1.1 200")
        && response.contains("\"service\":\"mcp-cad-studio\"")
    {
        PortState::StudioReady
    } else {
        PortState::OccupiedByOther
    }
}

fn wait_for_server_ready(
    port: u16,
    child: &mut Child,
    server_log: &Path,
    timeout: Duration,
) -> Result<(), String> {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if probe_server_port(port) == PortState::StudioReady {
            return Ok(());
        }
        if let Ok(Some(status)) = child.try_wait() {
            let tail = read_log_tail(server_log, 15);
            return Err(format!(
                "Сервер MCP-CAD Studio завершился с кодом {status}.\n\n\
                 Последние строки лога ({}):\n{tail}",
                server_log.display()
            ));
        }
        thread::sleep(Duration::from_millis(120));
    }

    let tail = read_log_tail(server_log, 15);
    Err(format!(
        "Превышено время ожидания запуска сервера на порту {port}.\n\n\
         Лог ({}):\n{tail}",
        server_log.display()
    ))
}

fn read_log_tail(path: &Path, max_lines: usize) -> String {
    let Ok(content) = fs::read_to_string(path) else {
        return "(лог пуст или недоступен)".to_string();
    };
    let lines: Vec<&str> = content.lines().collect();
    let start = lines.len().saturating_sub(max_lines);
    let joined = lines[start..].join("\n");
    if joined.trim().is_empty() {
        "(лог пуст)".to_string()
    } else {
        joined
    }
}

fn log_line(path: &Path, msg: &str) {
    if let Ok(mut file) = OpenOptions::new().create(true).append(true).open(path) {
        let _ = writeln!(file, "{msg}");
    }
}

fn find_workspace_root() -> Option<PathBuf> {
    if let Ok(exe) = env::current_exe() {
        if let Some(dir) = exe.parent() {
            if let Some(found) = walk_up_for_workspace(dir) {
                return Some(found);
            }
        }
    }
    if let Ok(cwd) = env::current_dir() {
        if let Some(found) = walk_up_for_workspace(&cwd) {
            return Some(found);
        }
    }
    None
}

fn walk_up_for_workspace(start: &Path) -> Option<PathBuf> {
    let mut current = Some(start);
    while let Some(dir) = current {
        if dir.join("package.json").is_file() && dir.join("server.ts").is_file() {
            return Some(dir.to_path_buf());
        }
        current = dir.parent();
    }
    None
}

fn find_node_exe() -> Option<PathBuf> {
    if let Some(found) = find_in_path("node.exe") {
        return Some(found);
    }
    let candidates = [
        env::var("ProgramFiles")
            .ok()
            .map(|p| PathBuf::from(p).join("nodejs").join("node.exe")),
        env::var("ProgramFiles(x86)")
            .ok()
            .map(|p| PathBuf::from(p).join("nodejs").join("node.exe")),
        env::var("LocalAppData").ok().map(|p| {
            PathBuf::from(p)
                .join("Programs")
                .join("nodejs")
                .join("node.exe")
        }),
    ];
    candidates.into_iter().flatten().find(|p| p.is_file())
}

fn resolve_browser_profile_dir() -> PathBuf {
    if let Ok(local_app_data) = env::var("LocalAppData") {
        let trimmed = local_app_data.trim();
        if !trimmed.is_empty() {
            return PathBuf::from(trimmed)
                .join("MCP-CAD Studio")
                .join("browser-profile");
        }
    }
    env::temp_dir()
        .join("mcp-cad-studio")
        .join("browser-profile")
}

fn find_app_browser() -> Option<PathBuf> {
    let pf86 = env::var("ProgramFiles(x86)").ok();
    let pf = env::var("ProgramFiles").ok();
    let local = env::var("LocalAppData").ok();

    let candidates = [
        pf86.as_deref()
            .map(|p| Path::new(p).join(r"Microsoft\Edge\Application\msedge.exe")),
        pf.as_deref()
            .map(|p| Path::new(p).join(r"Microsoft\Edge\Application\msedge.exe")),
        local
            .as_deref()
            .map(|p| Path::new(p).join(r"Microsoft\Edge\Application\msedge.exe")),
        pf.as_deref()
            .map(|p| Path::new(p).join(r"Google\Chrome\Application\chrome.exe")),
        pf86.as_deref()
            .map(|p| Path::new(p).join(r"Google\Chrome\Application\chrome.exe")),
        local
            .as_deref()
            .map(|p| Path::new(p).join(r"Google\Chrome\Application\chrome.exe")),
    ];

    candidates
        .into_iter()
        .flatten()
        .find(|p| p.is_file())
        .or_else(|| find_in_path("msedge.exe"))
        .or_else(|| find_in_path("chrome.exe"))
}

fn find_in_path(exe_name: &str) -> Option<PathBuf> {
    let path_var = env::var_os("PATH")?;
    for dir in env::split_paths(&path_var) {
        let candidate = dir.join(exe_name);
        if candidate.is_file() {
            return Some(candidate);
        }
    }
    None
}

fn run_npm_install(root: &Path) -> Result<(), String> {
    let npm = find_in_path("npm.cmd")
        .or_else(|| {
            env::var("ProgramFiles")
                .ok()
                .map(|p| PathBuf::from(p).join("nodejs").join("npm.cmd"))
                .filter(|p| p.is_file())
        })
        .ok_or_else(|| "Не найден npm.cmd для установки зависимостей.".to_string())?;

    let mut cmd = Command::new(&npm);
    cmd.current_dir(root)
        .arg("install")
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    win::configure_no_window(&mut cmd);

    let status = cmd
        .status()
        .map_err(|e| format!("Не удалось запустить npm install: {e}"))?;
    if !status.success() {
        return Err(format!("npm install завершился с ошибкой ({status})."));
    }
    Ok(())
}

fn open_url_default(url: &str) -> Result<(), String> {
    let mut cmd = Command::new("cmd.exe");
    cmd.args(["/C", "start", "", url]);
    win::configure_no_window(&mut cmd);
    cmd.spawn()
        .map_err(|e| format!("Не удалось открыть ссылку {url}: {e}"))?;
    Ok(())
}

fn show_error(title: &str, msg: &str) {
    win::message_box(title, msg, win::MB_OK | win::MB_ICONERROR);
}

fn show_info(title: &str, msg: &str) {
    win::message_box(title, msg, win::MB_OK | win::MB_ICONINFORMATION);
}

fn show_yes_no(title: &str, msg: &str) -> bool {
    win::message_box(title, msg, win::MB_YESNO | win::MB_ICONWARNING) == win::IDYES
}

#[cfg(windows)]
mod win {
    use std::ffi::OsStr;
    use std::os::windows::ffi::OsStrExt;
    use std::os::windows::io::AsRawHandle;
    use std::os::windows::process::CommandExt;
    use std::process::{Child, Command};
    use std::ptr;

    pub type Handle = *mut std::ffi::c_void;
    pub type Hwnd = *mut std::ffi::c_void;
    pub type Bool = i32;

    pub const CREATE_NO_WINDOW: u32 = 0x0800_0000;
    pub const ERROR_ALREADY_EXISTS: u32 = 183;
    pub const JOB_OBJECT_EXTENDED_LIMIT_INFORMATION_CLASS: u32 = 9;
    pub const JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE: u32 = 0x0000_2000;

    pub const MB_OK: u32 = 0x0000_0000;
    pub const MB_YESNO: u32 = 0x0000_0004;
    pub const MB_ICONERROR: u32 = 0x0000_0010;
    pub const MB_ICONWARNING: u32 = 0x0000_0030;
    pub const MB_ICONINFORMATION: u32 = 0x0000_0040;
    pub const IDYES: i32 = 6;
    pub const SW_RESTORE: i32 = 9;

    #[repr(C)]
    #[derive(Default)]
    pub struct JobObjectBasicLimitInformation {
        pub per_process_user_time_limit: i64,
        pub per_job_user_time_limit: i64,
        pub limit_flags: u32,
        pub minimum_working_set_size: usize,
        pub maximum_working_set_size: usize,
        pub active_process_limit: u32,
        pub affinity: usize,
        pub priority_class: u32,
        pub scheduling_class: u32,
    }

    #[repr(C)]
    #[derive(Default)]
    pub struct IoCounters {
        pub read_operation_count: u64,
        pub write_operation_count: u64,
        pub other_operation_count: u64,
        pub read_transfer_count: u64,
        pub write_transfer_count: u64,
        pub other_transfer_count: u64,
    }

    #[repr(C)]
    #[derive(Default)]
    pub struct JobObjectExtendedLimitInformation {
        pub basic_limit_information: JobObjectBasicLimitInformation,
        pub io_info: IoCounters,
        pub process_memory_limit: usize,
        pub job_memory_limit: usize,
        pub peak_process_memory_used: usize,
        pub peak_job_memory_used: usize,
    }

    #[link(name = "kernel32")]
    extern "system" {
        fn CreateJobObjectW(security_attrs: *const std::ffi::c_void, name: *const u16) -> Handle;
        fn SetInformationJobObject(
            job: Handle,
            info_class: u32,
            info: *const std::ffi::c_void,
            info_len: u32,
        ) -> Bool;
        fn AssignProcessToJobObject(job: Handle, process: Handle) -> Bool;
        fn CreateMutexW(
            security_attrs: *const std::ffi::c_void,
            initial_owner: Bool,
            name: *const u16,
        ) -> Handle;
        fn CloseHandle(handle: Handle) -> Bool;
        fn GetLastError() -> u32;
    }

    #[link(name = "user32")]
    extern "system" {
        fn MessageBoxW(hwnd: Hwnd, text: *const u16, caption: *const u16, flags: u32) -> i32;
        fn EnumWindows(
            callback: extern "system" fn(Hwnd, isize) -> Bool,
            lparam: isize,
        ) -> Bool;
        fn IsWindowVisible(hwnd: Hwnd) -> Bool;
        fn IsIconic(hwnd: Hwnd) -> Bool;
        fn GetWindowTextW(hwnd: Hwnd, buf: *mut u16, max_count: i32) -> i32;
        fn ShowWindow(hwnd: Hwnd, cmd_show: i32) -> Bool;
        fn SetForegroundWindow(hwnd: Hwnd) -> Bool;
    }

    fn to_wide(s: &str) -> Vec<u16> {
        OsStr::new(s).encode_wide().chain(std::iter::once(0)).collect()
    }

    pub fn configure_no_window(cmd: &mut Command) {
        cmd.creation_flags(CREATE_NO_WINDOW);
    }

    pub fn message_box(title: &str, text: &str, flags: u32) -> i32 {
        let w_title = to_wide(title);
        let w_text = to_wide(text);
        unsafe { MessageBoxW(ptr::null_mut(), w_text.as_ptr(), w_title.as_ptr(), flags) }
    }

    pub struct MutexGuard(Handle);

    impl Drop for MutexGuard {
        fn drop(&mut self) {
            if !self.0.is_null() {
                unsafe {
                    CloseHandle(self.0);
                }
            }
        }
    }

    pub enum InstanceState {
        Primary(MutexGuard),
        AlreadyRunning,
    }

    pub fn acquire_single_instance(name: &str) -> InstanceState {
        let w_name = to_wide(name);
        let handle = unsafe { CreateMutexW(ptr::null(), 0, w_name.as_ptr()) };
        if handle.is_null() {
            return InstanceState::Primary(MutexGuard(ptr::null_mut()));
        }
        let last_err = unsafe { GetLastError() };
        if last_err == ERROR_ALREADY_EXISTS {
            unsafe {
                CloseHandle(handle);
            }
            InstanceState::AlreadyRunning
        } else {
            InstanceState::Primary(MutexGuard(handle))
        }
    }

    pub struct JobObject(Handle);

    impl JobObject {
        pub fn create_kill_on_close() -> Result<Self, u32> {
            let handle = unsafe { CreateJobObjectW(ptr::null(), ptr::null()) };
            if handle.is_null() {
                return Err(unsafe { GetLastError() });
            }
            let mut info = JobObjectExtendedLimitInformation::default();
            info.basic_limit_information.limit_flags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
            let ok = unsafe {
                SetInformationJobObject(
                    handle,
                    JOB_OBJECT_EXTENDED_LIMIT_INFORMATION_CLASS,
                    (&info as *const JobObjectExtendedLimitInformation).cast(),
                    std::mem::size_of::<JobObjectExtendedLimitInformation>() as u32,
                )
            };
            if ok == 0 {
                let err = unsafe { GetLastError() };
                unsafe {
                    CloseHandle(handle);
                }
                return Err(err);
            }
            Ok(Self(handle))
        }

        pub fn assign_child(&self, child: &Child) -> Result<(), u32> {
            let proc_handle = child.as_raw_handle() as Handle;
            let ok = unsafe { AssignProcessToJobObject(self.0, proc_handle) };
            if ok == 0 {
                Err(unsafe { GetLastError() })
            } else {
                Ok(())
            }
        }
    }

    impl Drop for JobObject {
        fn drop(&mut self) {
            if !self.0.is_null() {
                unsafe {
                    CloseHandle(self.0);
                }
            }
        }
    }

    struct WindowSearch<'a> {
        needle: &'a str,
        found: Option<Hwnd>,
    }

    extern "system" fn enum_windows_cb(hwnd: Hwnd, lparam: isize) -> Bool {
        unsafe {
            if IsWindowVisible(hwnd) == 0 {
                return 1;
            }
            let search = &mut *(lparam as *mut WindowSearch<'_>);
            let mut buf = [0u16; 512];
            let len = GetWindowTextW(hwnd, buf.as_mut_ptr(), buf.len() as i32);
            if len > 0 {
                let title = String::from_utf16_lossy(&buf[..len as usize]);
                if title.contains(search.needle) {
                    search.found = Some(hwnd);
                    return 0;
                }
            }
            1
        }
    }

    fn find_visible_window_by_title(needle: &str) -> Option<Hwnd> {
        let mut search = WindowSearch {
            needle,
            found: None,
        };
        unsafe {
            EnumWindows(
                enum_windows_cb,
                (&mut search as *mut WindowSearch<'_>) as isize,
            );
        }
        search.found
    }

    pub fn has_visible_window_by_title(needle: &str) -> bool {
        find_visible_window_by_title(needle).is_some()
    }

    pub fn focus_window_by_title(needle: &str) -> bool {
        let Some(hwnd) = find_visible_window_by_title(needle) else {
            return false;
        };
        unsafe {
            if IsIconic(hwnd) != 0 {
                ShowWindow(hwnd, SW_RESTORE);
            }
            SetForegroundWindow(hwnd);
        }
        true
    }
}

#[cfg(not(windows))]
mod win {
    use std::process::{Child, Command};

    pub const MB_OK: u32 = 0;
    pub const MB_YESNO: u32 = 4;
    pub const MB_ICONERROR: u32 = 16;
    pub const MB_ICONWARNING: u32 = 48;
    pub const MB_ICONINFORMATION: u32 = 64;
    pub const IDYES: i32 = 6;

    pub struct MutexGuard;
    pub enum InstanceState {
        Primary(MutexGuard),
        AlreadyRunning,
    }
    pub struct JobObject;

    impl JobObject {
        pub fn create_kill_on_close() -> Result<Self, u32> {
            Ok(Self)
        }
        pub fn assign_child(&self, _child: &Child) -> Result<(), u32> {
            Ok(())
        }
    }

    pub fn configure_no_window(_cmd: &mut Command) {}
    pub fn message_box(title: &str, text: &str, _flags: u32) -> i32 {
        eprintln!("[{title}] {text}");
        0
    }
    pub fn acquire_single_instance(_name: &str) -> InstanceState {
        InstanceState::Primary(MutexGuard)
    }
    pub fn has_visible_window_by_title(_needle: &str) -> bool {
        false
    }
    pub fn focus_window_by_title(_needle: &str) -> bool {
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[cfg(all(windows, target_pointer_width = "64"))]
    #[test]
    fn job_object_struct_matches_win64_abi_size() {
        assert_eq!(
            std::mem::size_of::<win::JobObjectBasicLimitInformation>(),
            64
        );
        assert_eq!(std::mem::size_of::<win::IoCounters>(), 48);
        assert_eq!(
            std::mem::size_of::<win::JobObjectExtendedLimitInformation>(),
            144
        );
    }

    #[test]
    fn walk_up_finds_workspace_root() {
        let crate_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let root = walk_up_for_workspace(&crate_dir).expect("should find repo root");
        assert!(root.join("package.json").is_file());
        assert!(root.join("server.ts").is_file());
    }

    #[cfg(windows)]
    #[test]
    fn job_object_can_be_created_with_kill_on_close() {
        let job = win::JobObject::create_kill_on_close().expect("JobObject creation must succeed");
        drop(job);
    }
}
