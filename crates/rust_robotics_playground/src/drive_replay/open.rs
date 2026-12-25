//! Files from the visitor's computer: they stay there, nothing is sent.

/// Name and contents, or what went wrong.
pub type Opened = Result<(String, Vec<u8>), String>;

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
