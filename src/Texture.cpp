#include "Texture.h"
#include <png.h>

bool load_diffuse_textures(const std::string & texture_dir, std::vector<MeshMaterial> & materials, std::vector<Texture> & textures)
{
    // Clear the texture list from any previous load.
    textures.clear();

    // Visit every character material in material ID order.
    for (int i = 0; i < materials.size(); i++)
    {
        materials[i].texture_id = -1;

        // Skip materials that use a flat color or are not rendered.
        if (!materials[i].has_texture || materials[i].skip)
        {
            continue;
        }

        // Build the path to the diffuse texture file.
        std::string filename = texture_dir + "/" + materials[i].texture;

        // Ask libpng to read the image as packed eight-bit RGB data.
        png_image image = {};
        image.version = PNG_IMAGE_VERSION;
        if (!png_image_begin_read_from_file(&image, filename.c_str()))
        {
            return false;
        }
        image.format = PNG_FORMAT_RGB;

        // Allocate a texture buffer with three bytes per pixel.
        Texture texture;
        texture.width = image.width;
        texture.height = image.height;
        texture.rgb.resize(PNG_IMAGE_SIZE(image));

        // Copy the decoded image into the texture buffer.
        if (!png_image_finish_read(&image, NULL, texture.rgb.data(), 0, NULL))
        {
            png_image_free(&image);
            return false;
        }
        png_image_free(&image);

        // Record which texture belongs to this material.
        materials[i].texture_id = textures.size();
        textures.push_back(texture);
    }

    return true;
}
