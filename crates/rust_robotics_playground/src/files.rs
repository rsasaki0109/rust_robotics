//! Files from the visitor's computer: they stay there, nothing is sent.

/// Name and contents, or what went wrong.
pub type Opened = Result<(String, Vec<u8>), String>;

/// Many files at once, by their paths with `/` between the folders.
pub type Folder = Vec<(String, Handle)>;

/// A file that is read once it is needed.
#[derive(Clone)]
pub enum Handle {
    #[cfg(target_arch = "wasm32")]
    Web(web_sys::File),
    #[cfg(not(target_arch = "wasm32"))]
    Disk(std::path::PathBuf),
    Packed(crate::zip::Packed),
    Bytes(std::rc::Rc<[u8]>),
}

/// The end of a file name, in lower case.
pub fn ending(path: &str) -> String {
    let name = path.rsplit('/').next().unwrap_or(path);
    let end = name.rsplit_once('.').map_or("", |(_, end)| end);
    end.to_ascii_lowercase()
}

/// Whether a robot description has files like this one that matter here.
pub fn of_robot(path: &str) -> bool {
    // Where the files of a robot are, in packages for MoveIt.
    let path = path
        .strip_suffix("/.setup_assistant")
        .map_or(path, |_| "a.yaml");
    let hidden = path
        .split('/')
        .any(|part| part.starts_with('.') && part != "..");
    let endings = [
        "urdf", "xacro", "srdf", "xml", "yaml", "yml", "stl", "obj", "dae", "zip",
    ];
    !hidden && (endings.contains(&&ending(path)[..]) || is_launch(path))
}

/// A launch file, which may have some of the settings for MoveIt.
pub fn is_launch(path: &str) -> bool {
    let mut parts = path.rsplit('/');
    let name = parts.next().unwrap_or_default();
    name.ends_with(".py") && parts.next() == Some("launch")
}

/// A file read, or why it was not.
type Read = (String, Result<Vec<u8>, String>);

/// Reads many files, some of them later.
#[derive(Default)]
pub struct Reader {
    #[cfg_attr(not(target_arch = "wasm32"), allow(dead_code))]
    later: std::rc::Rc<std::cell::RefCell<Vec<Read>>>,
    now: Vec<Read>,
    left: usize,
}

impl Reader {
    #[cfg_attr(not(target_arch = "wasm32"), allow(unused_variables))]
    pub fn read(&mut self, ctx: &egui::Context, files: Folder) {
        self.left += files.len();
        #[cfg(target_arch = "wasm32")]
        let mut slow = Vec::new();
        for (path, handle) in files {
            let read = match handle {
                #[cfg(target_arch = "wasm32")]
                Handle::Web(file) => {
                    slow.push((path, file));
                    continue;
                }
                #[cfg(not(target_arch = "wasm32"))]
                Handle::Disk(file) => std::fs::read(file).map_err(|e| e.to_string()),
                Handle::Packed(file) => file.unpack(),
                Handle::Bytes(bytes) => Ok(bytes.to_vec()),
            };
            self.now.push((path, read));
        }
        #[cfg(target_arch = "wasm32")]
        {
            let (later, ctx) = (self.later.clone(), ctx.clone());
            wasm_bindgen_futures::spawn_local(async move {
                for (path, file) in slow {
                    let read = web::contents(&file).await;
                    later.borrow_mut().push((path, read));
                    ctx.request_repaint();
                }
            });
        }
    }

    /// Those that are read by now.
    pub fn take(&mut self) -> Vec<Read> {
        let mut read = std::mem::take(&mut self.now);
        read.append(&mut self.later.borrow_mut());
        self.left -= read.len();
        read
    }

    /// Files still to come.
    pub fn left(&self) -> usize {
        self.left
    }
}

/// A folder dropped on the window, or several files at once, and those chosen.
#[cfg(not(target_arch = "wasm32"))]
pub fn folder(ctx: &egui::Context) -> Option<Folder> {
    let dropped = ctx.input(|i| i.raw.dropped_files.clone());
    let paths: Vec<_> = dropped.into_iter().filter_map(|f| f.path).collect();
    let many = paths.len() > 1 || paths.iter().any(|p| p.is_dir());
    many.then(|| paths.iter().flat_map(|p| walk(p)).collect())
}

/// All that matters in a folder on the disk, or the file itself.
#[cfg(not(target_arch = "wasm32"))]
pub fn walk(path: &std::path::Path) -> Folder {
    let above = path.parent().unwrap_or(path).to_path_buf();
    let (mut found, mut next) = (Vec::new(), vec![path.to_path_buf()]);
    while let Some(path) = next.pop() {
        if let Ok(inside) = std::fs::read_dir(&path) {
            next.extend(inside.flatten().map(|e| e.path()));
            continue;
        }
        let name = path.strip_prefix(&above).unwrap_or(&path);
        let name = name.to_string_lossy().replace('\\', "/");
        if of_robot(&name) {
            found.push((name, Handle::Disk(path)));
        }
    }
    found
}

/// The files that belong to a robot description: the package that it is in, or
/// else its folder.
#[cfg(not(target_arch = "wasm32"))]
pub fn around(path: &std::path::Path) -> Option<Folder> {
    let end = ending(&path.to_string_lossy());
    if path.is_dir() || end != "urdf" && end != "xacro" {
        return path.is_dir().then(|| walk(path));
    }
    let path = path.canonicalize().ok()?;
    let mut near = path.ancestors().skip(1).take(4);
    let package = near.find(|dir| dir.join("package.xml").is_file());
    let mut all = walk(package.or(path.parent())?);
    // This one, not any other that is there. A xacro file can include others.
    all.retain(|(name, handle)| {
        ending(name) != "urdf" || matches!(handle, Handle::Disk(file) if *file == path)
    });
    Some(all)
}

/// A file for the visitor. Says where it is, if it can.
#[cfg(not(target_arch = "wasm32"))]
pub fn save(name: &str, bytes: &[u8]) -> String {
    let path = std::env::current_dir().unwrap_or_default().join(name);
    match std::fs::write(&path, bytes) {
        Ok(()) => format!("Saved as {}", path.display()),
        Err(e) => format!("{}: {e}", path.display()),
    }
}

#[cfg(target_arch = "wasm32")]
pub use web::{choose, folder, listen, save};

#[cfg(target_arch = "wasm32")]
mod web {
    use std::cell::RefCell;

    use wasm_bindgen::prelude::*;

    use super::{Folder, Handle};

    // The File System API of browsers hands out folders through callbacks only.
    #[wasm_bindgen(inline_js = r#"
const ENDINGS = /\.(urdf|xacro|srdf|xml|ya?ml|stl|obj|dae|zip)$/i;
const SKIPPED = new Set(['node_modules', 'build', 'log']);
const MOST = 20000;
const LAUNCH = /(^|\/)launch\/[^/]*\.py$/;
const wanted = (path) => LAUNCH.test(path) || /(^|\/)[^.][^/]*\/\.setup_assistant$/.test(path) || ENDINGS.test(path) && !/(^|\/)\.[^.]/.test(path);
async function walk(entry, all) {
  if (all.length >= MOST) return;
  if (entry.isFile) {
    if (!wanted(entry.fullPath)) return;
    const file = await new Promise((done) => entry.file(done, () => done(null)));
    if (file) all.push([entry.fullPath, file]);
  } else if (!entry.name.startsWith('.') && !SKIPPED.has(entry.name)) {
    const reader = entry.createReader();
    for (;;) {
      const some = await new Promise((done) => reader.readEntries(done, () => done([])));
      if (!some.length) break;
      await Promise.all(some.map((one) => walk(one, all)));
    }
  }
}
const pack = (all, found) => found(all.map((f) => f[0]), all.map((f) => f[1]));
const listed = (files) => [...files]
  .map((f) => [f.webkitRelativePath || f.name, f])
  .filter((f) => wanted(f[0]))
  .slice(0, MOST);
export function on_drop(found) {
  window.addEventListener('drop', (event) => {
    const data = event.dataTransfer;
    if (!data) return;
    // Only now: later on the list is empty.
    const files = [...data.files];
    const entries = [...data.items].map((i) => i.webkitGetAsEntry?.()).filter(Boolean);
    const folders = entries.some((e) => e.isDirectory);
    if (!folders && files.length < 2) return;
    event.preventDefault();
    event.stopPropagation();
    if (!folders) { pack(listed(files), found); return; }
    (async () => {
      const all = [];
      await Promise.all(entries.map((entry) => walk(entry, all)));
      pack(all, found);
    })();
  }, true);
}
let dialog;
export function on_choose(folder, found) {
  dialog = document.createElement('input');
  dialog.type = 'file';
  dialog.multiple = true;
  if (folder) dialog.webkitdirectory = true;
  dialog.onchange = () => pack(listed(dialog.files), found);
  dialog.click();
}
export function download(name, bytes) {
  const link = document.createElement('a');
  link.href = URL.createObjectURL(new Blob([bytes]));
  link.download = name;
  link.click();
  setTimeout(() => URL.revokeObjectURL(link.href), 10000);
}
"#)]
    extern "C" {
        fn on_drop(found: &JsValue);
        fn on_choose(folder: bool, found: &JsValue);
        fn download(name: &str, bytes: &[u8]);
    }

    thread_local! {
        static CAME: RefCell<Option<Folder>> = const { RefCell::new(None) };
        /// Kept as long as it may be called: from the first call on.
        static FOUND: RefCell<Option<JsValue>> = const { RefCell::new(None) };
    }

    fn found(ctx: &egui::Context) -> JsValue {
        let make = || {
            let ctx = ctx.clone();
            let found = move |paths: js_sys::Array, files: js_sys::Array| {
                let files = paths.iter().zip(files.iter()).filter_map(|(path, file)| {
                    let path = path.as_string()?;
                    let path = path.trim_start_matches('/').to_owned();
                    Some((path, Handle::Web(file.dyn_into().ok()?)))
                });
                CAME.set(Some(files.collect()));
                ctx.request_repaint();
            };
            Closure::<dyn FnMut(js_sys::Array, js_sys::Array)>::new(found).into_js_value()
        };
        FOUND.with_borrow_mut(|kept| kept.get_or_insert_with(make).clone())
    }

    /// Takes folders that are dropped from now on; egui knows only files.
    pub fn listen(ctx: &egui::Context) {
        on_drop(&found(ctx));
    }

    /// The browser's own dialog, for a folder or for files.
    pub fn choose(ctx: &egui::Context, folder: bool) {
        on_choose(folder, &found(ctx));
    }

    /// A folder that was dropped or chosen, or several files.
    pub fn folder(_: &egui::Context) -> Option<Folder> {
        CAME.take()
    }

    pub fn save(name: &str, bytes: &[u8]) -> String {
        download(name, bytes);
        format!("Saved {name}")
    }

    pub async fn contents(file: &web_sys::File) -> Result<Vec<u8>, String> {
        let read = wasm_bindgen_futures::JsFuture::from(file.array_buffer()).await;
        let read = read.map_err(|_| "it could not be read".to_owned())?;
        Ok(js_sys::Uint8Array::new(&read).to_vec())
    }
}

/// Files dropped on the window in this frame.
pub fn dropped(ctx: &egui::Context) -> Option<Opened> {
    let file = ctx.input(|i| i.raw.dropped_files.first().cloned())?;
    if let Some(bytes) = file.bytes {
        return Some(Ok((file.name, bytes.to_vec())));
    }
    let path = file.path?;
    Some(read(&path))
}

pub fn read(path: &std::path::Path) -> Opened {
    let name = path.file_name().unwrap_or(path.as_os_str());
    let bytes = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    Ok((name.to_string_lossy().into_owned(), bytes))
}

/// The browser's own file dialog.
#[cfg(target_arch = "wasm32")]
#[derive(Default)]
pub struct Picker {
    opened: std::rc::Rc<std::cell::RefCell<Option<Opened>>>,
    /// Kept as long as it may be called.
    dialog: Option<(
        web_sys::HtmlInputElement,
        wasm_bindgen::closure::Closure<dyn FnMut()>,
    )>,
}

#[cfg(target_arch = "wasm32")]
impl Picker {
    pub fn show(&mut self, ctx: &egui::Context) {
        use wasm_bindgen::{closure::Closure, JsCast as _};
        let input = web_sys::window()
            .and_then(|w| w.document())
            .and_then(|d| d.create_element("input").ok())
            .and_then(|e| e.dyn_into::<web_sys::HtmlInputElement>().ok());
        let Some(input) = input else { return };
        input.set_type("file");
        let (chosen, opened, ctx) = (input.clone(), self.opened.clone(), ctx.clone());
        let changed = Closure::<dyn FnMut()>::new(move || {
            let Some(file) = chosen.files().and_then(|files| files.get(0)) else {
                return;
            };
            let (opened, ctx) = (opened.clone(), ctx.clone());
            wasm_bindgen_futures::spawn_local(async move {
                let read = wasm_bindgen_futures::JsFuture::from(file.array_buffer()).await;
                *opened.borrow_mut() = Some(match read {
                    Ok(buffer) => Ok((file.name(), js_sys::Uint8Array::new(&buffer).to_vec())),
                    Err(_) => Err(format!("{} could not be read", file.name())),
                });
                ctx.request_repaint();
            });
        });
        input.set_onchange(Some(changed.as_ref().unchecked_ref()));
        input.click();
        self.dialog = Some((input, changed));
    }

    pub fn take(&mut self) -> Option<Opened> {
        self.opened.borrow_mut().take()
    }
}
