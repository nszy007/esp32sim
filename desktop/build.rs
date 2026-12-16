//! Embeds the Windows icon + version resource into the executable.
//! Requires `rc.exe` from the Windows SDK (found via the `RC` env var, PATH, or the default
//! Windows Kits install directories).

use std::path::{Path, PathBuf};
use std::process::Command;

fn find_rc() -> Option<PathBuf> {
    if let Some(rc) = std::env::var_os("RC") {
        let p = PathBuf::from(rc);
        if p.is_file() {
            return Some(p);
        }
    }
    if let Ok(path) = std::env::var("PATH") {
        for dir in std::env::split_paths(&path) {
            let cand = dir.join("rc.exe");
            if cand.is_file() {
                return Some(cand);
            }
            let cand = dir.join("RC.EXE");
            if cand.is_file() {
                return Some(cand);
            }
        }
    }
    for root in [
        r"C:\Program Files (x86)\Windows Kits\10\bin",
        r"C:\Program Files\Windows Kits\10\bin",
    ] {
        let root = Path::new(root);
        let Ok(read) = std::fs::read_dir(root) else { continue };
        let mut versions: Vec<PathBuf> = read.filter_map(|e| e.ok().map(|e| e.path())).collect();
        versions.sort();
        for ver in versions.into_iter().rev() {
            for arch in ["x64", "arm64", "x86"] {
                let cand = ver.join(arch).join("rc.exe");
                if cand.is_file() {
                    return Some(cand);
                }
            }
        }
    }
    None
}

fn main() {
    println!("cargo:rerun-if-changed=app.rc");
    println!("cargo:rerun-if-changed=assets/app.ico");
    println!("cargo:rerun-if-changed=build.rs");
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() != Ok("windows") {
        return;
    }
    let Some(rc) = find_rc() else {
        println!("cargo:warning=rc.exe not found; executable icon/version resource skipped");
        return;
    };
    let manifest = PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").unwrap());
    let out = PathBuf::from(std::env::var("OUT_DIR").unwrap());
    let res = out.join("cardputer_adv_res.res");
    let status = Command::new(&rc)
        .current_dir(&manifest)
        .arg("/nologo")
        .arg("/fo")
        .arg(&res)
        .arg("app.rc")
        .status();
    match status {
        Ok(s) if s.success() && res.is_file() => {
            println!("cargo:rustc-link-arg={}", res.display());
        }
        Ok(s) => println!("cargo:warning=rc.exe failed ({s}); executable icon/version resource skipped"),
        Err(e) => println!("cargo:warning=failed to run rc.exe ({e}); executable icon/version resource skipped"),
    }
}
