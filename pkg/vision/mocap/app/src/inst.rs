use std::sync::Arc;
use std::collections::HashMap;
use std::time::Instant;

use common::bytes::Bytes;
use common::hash::FastHasherBuilder;
use common::errors::*;
use webview::*;
use mocap_proto::mocap::*;
use mocap_manager::*;
use mocap_manager::side_channel::*;
use file::{project_path, LocalPath, LocalPathBuf};
use executor::channel::spsc;
use executor::sync::SyncMutex;
use image::format::qoi::QOIDecoder;


use crate::protocol::*;
use crate::config::*;
use crate::http_server::*;
use crate::ui_message_handler::*;

#[derive(Args)]
pub struct MocapAppArgs {
    data_dir: Option<LocalPathBuf>,

    #[arg(default = false)]
    enable_devtools: bool, 

    /// If set, the RPC server is started on this port when the app opens.
    rpc_port: Option<u16>,

    /// If set, the cameras start with this frame rate instead of being stopped.
    frame_rate: Option<u32>,
}

pub struct MocapApp {
    shared: Arc<Shared>
}

/*
TODOs:
- Give the app a secret key and the port it is running on.
*/

struct Shared {
    http_server: AppHttpServer,
}

impl MocapApp {

    pub async fn create(args: MocapAppArgs) -> Result<()> {
        let data_dir = match args.data_dir {
            Some(v) => v,
            None => file::local_app_data_dir("mocap")?
        };

        file::create_dir_all(&data_dir).await?;

        let config = read_base_config(&data_dir).await?;

        let mut overrides = MocapManagerConfig::default();
        if let Some(port) = args.rpc_port {
            overrides.aux_rpc_server_mut().set_port(port as u32);
            overrides.aux_rpc_server_mut().set_autostart(true);
        }
        if let Some(frame_rate) = args.frame_rate {
            overrides.initial_camera_config_mut().set_frame_rate(frame_rate);
        }

        let manager = Arc::new(MocapManager::create(
            config,
            &overrides,
            data_dir.clone(),
        ).await?);

        let side_channel = Arc::new(DataSideChannel::create());
        manager.set_side_channel(side_channel.clone()).await?;

        let http_server = AppHttpServer::create(&data_dir, manager.to_service(), side_channel).await?;
        let http_port = http_server.port();

        let shared = Arc::new(Shared {
            http_server,
        });

        /*
        TODO
        pub fn with_cookie(mut self, name: &str, value: &str, domain: &str, path: &str, http_only: bool, secure: bool) -> Self {
        */

        // TODO: Should also exit on internal manager failures.

        let mut builder = WebViewBuilder::new("Mocap Manager", 1920, 1080)
            .load_url(&format!("http://127.0.0.1:{}", http_port))
            .with_icon(Self::load_icon().await?)
            .with_prefer_dark_theme(true)
            .with_user_data_dir(data_dir.join("webview").to_str().unwrap())
            .on_message(handle_ui_message)
            .with_titlebar(false);

        if args.enable_devtools {
            builder = builder
                .with_devtools(true)
                .with_devtools_auto_open(true);
        }

        builder.run()?;

        Ok(())
    }

    async fn load_icon() -> Result<webview::Icon> {
        let data = file::read_asset("out/mocap_app/icons/icon.qoi").await?;
        let image = QOIDecoder::new().decode(&data)?;

        Ok(webview::Icon {
            width: image.width() as u32,
            height: image.height() as u32,
            rgba: image.array.data
        })
    }
}