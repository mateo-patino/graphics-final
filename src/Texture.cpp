#include "Texture.h"
#include <png.h>
#include <cmath>

static double srgb_to_linear(unsigned char value)
{
    // Convert the byte value into an sRGB value in the range [0,1].
    double c = static_cast<double>(value) / 255.0;

    // Decode the sRGB value into a linear-light value.
    if (c <= 0.04045) return c / 12.92;
    return std::pow((c + 0.055) / 1.055, 2.4);
}

static int wrap_texture_coordinate(int coordinate, int size)
{
    // Wrap negative and positive coordinates into the texture range.
    int wrapped = coordinate % size;
    if (wrapped < 0) wrapped += size;
    return wrapped;
}

static Eigen::Vector3d read_texture_texel(const Texture & texture, int x, int y)
{
    // Wrap the requested texel coordinates into the texture range.
    int wrapped_x = wrap_texture_coordinate(x, texture.width);
    int wrapped_y = wrap_texture_coordinate(y, texture.height);

    // Find the RGB byte offset for the wrapped texel.
    int index = 3 * (wrapped_y * texture.width + wrapped_x);

    // Convert the texel's RGB bytes into linear color.
    return Eigen::Vector3d(srgb_to_linear(texture.rgb[index]), srgb_to_linear(texture.rgb[index + 1]), srgb_to_linear(texture.rgb[index + 2]));
}

Eigen::Vector3d Texture::sample(double u, double v) const
{
    // Return black if the texture has no image data.
    if (width <= 0 || height <= 0 || rgb.empty()) return Eigen::Vector3d::Zero();

    // Repeat texture coordinates outside the range [0,1].
    u -= std::floor(u);
    v -= std::floor(v);

    // Convert UV coordinates into image coordinates and flip the PNG vertical axis.
    double x = u * width - 0.5;
    double y = (1.0 - v) * height - 0.5;

    // Find the four neighboring texels and their interpolation weights.
    int x0 = static_cast<int>(std::floor(x));
    int y0 = static_cast<int>(std::floor(y));
    double fx = x - x0;
    double fy = y - y0;

    // Bilinearly interpolate the four neighboring texels.
    Eigen::Vector3d top = (1.0 - fx) * read_texture_texel(*this, x0, y0) + fx * read_texture_texel(*this, x0 + 1, y0);
    Eigen::Vector3d bottom = (1.0 - fx) * read_texture_texel(*this, x0, y0 + 1) + fx * read_texture_texel(*this, x0 + 1, y0 + 1);
    return (1.0 - fy) * top + fy * bottom;
}

/* NOTE: we need to link against libpng */

bool load_diffuse_textures(const std::string & texture_dir, std::vector<MeshMaterial> & materials, std::vector<Texture> & textures)
{
    // Clear the texture list from any previous load.
    textures.clear();

    // Visit every character material in material ID order.
    for (std::size_t i = 0; i < materials.size(); i++)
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
