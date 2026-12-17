# Render a Hit Proxy Image

In this example application, we demonstrate how to spawn a camera sensor object and use it to render a hit proxy image, i.e., an image where each pixel identifies the actor, component, and material slot that is visible at that pixel. Hit proxies are only available when running in the Unreal Editor, so before running this example, you must open the Unreal Editor and press play. You can run this example as follows.

```console
python run.py
```

You should see an OpenCV window that shows a randomly colored hit proxy image that matches what you see in the play-in-editor viewport. You can close the OpenCV window by pressing any key while it is in focus. Additionally, you should see an image saved in the same directory as this `README` file.

Translucent primitives are included in hit proxy images according to the editor's global "Allow Select Translucent" setting, which you can change as follows.

```python
editor.cdo.UEditorPerProjectUserSettings.bAllowSelectTranslucent = False
```
