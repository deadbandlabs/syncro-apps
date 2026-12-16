//! Spool layout: `<root>/<kind>/<name>`, in-flight pushes as `.<name>.part`
//!
//! Root is RAM tmpfs. `valid_xfer_name` forbids leading '.'; partials never
//! collide with finished files or show in LIST.
//!
//! Producers (cogboxd/tierodd):
//! * write temp name, rename into `<root>/<kind>/<name>`; in-place writes
//!   can be served half-written
//! * only `valid_xfer_name` names listed
//! * never use `.<x>.part`; deleted at startup

use std::fs;
use std::io;
use std::os::unix::fs::FileExt;
use std::path::{Path, PathBuf};

use syncro_protocol::preset::Crc32;
use syncro_protocol::xfer::{XferKind, valid_xfer_name};

pub fn kind_dir(root: &Path, kind: XferKind) -> PathBuf {
    root.join(kind.slug())
}

pub fn final_path(root: &Path, kind: XferKind, name: &str) -> PathBuf {
    kind_dir(root, kind).join(name)
}

pub fn part_path(root: &Path, kind: XferKind, name: &str) -> PathBuf {
    kind_dir(root, kind).join(format!(".{name}.part"))
}

/// Create per-kind dirs; drop stale partials (resume state is in memory)
pub fn prepare(root: &Path) -> io::Result<()> {
    for kind in XferKind::ALL {
        let dir = kind_dir(root, kind);
        fs::create_dir_all(&dir)?;
        for e in fs::read_dir(&dir)?.flatten() {
            let n = e.file_name();
            let n = n.to_string_lossy();
            if n.starts_with('.') && n.ends_with(".part") {
                let _ = fs::remove_file(e.path());
            }
        }
    }
    Ok(())
}

/// Unprivileged free bytes on fs holding `path`
pub fn free_bytes(path: &Path) -> io::Result<u64> {
    use std::os::unix::ffi::OsStrExt;
    let c = std::ffi::CString::new(path.as_os_str().as_bytes())?;
    // SAFETY: plain C struct, zeroed is valid
    let mut st: libc::statvfs = unsafe { std::mem::zeroed() };
    if unsafe { libc::statvfs(c.as_ptr(), &mut st) } != 0 {
        return Err(io::Error::last_os_error());
    }
    // from(): field widths differ armv7 vs x86_64
    #[allow(clippy::useless_conversion)]
    Ok(u64::from(st.f_bavail) * u64::from(st.f_frsize))
}

/// Length + CRC-32 of whole file; positional reads, cursor untouched
pub fn crc_file(f: &fs::File) -> io::Result<(u64, u32)> {
    let mut crc = Crc32::new();
    let mut buf = vec![0u8; 64 << 10];
    let mut len = 0u64;
    loop {
        let n = f.read_at(&mut buf, len)?;
        if n == 0 {
            return Ok((len, crc.finalize()));
        }
        crc.update(&buf[..n]);
        len += n as u64;
    }
}

/// Listable files of `kind` by name: regular, valid name, fits u32
pub fn list(root: &Path, kind: XferKind) -> io::Result<Vec<(String, u64)>> {
    let mut out = Vec::new();
    for e in fs::read_dir(kind_dir(root, kind))?.flatten() {
        let Ok(meta) = e.metadata() else { continue };
        let name = e.file_name();
        let Some(name) = name.to_str() else { continue };
        if meta.is_file() && valid_xfer_name(name.as_bytes()) && meta.len() <= u32::MAX as u64 {
            out.push((name.to_owned(), meta.len()));
        }
    }
    out.sort();
    Ok(out)
}
