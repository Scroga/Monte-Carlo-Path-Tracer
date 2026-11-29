#pragma once

#include <vector>
#include <cmath>
#include <omp.h>
#include <cassert>
#include "renderer.hpp"
#include "rng.hpp"

class PathTracer : public AbstractRenderer
{
private:
	Vec3f ComputeDirectLight(const Vec3f& surfacePoint, const Vec3f& normal, const Vec3f& incomingDir, const Material& mat) {
		CoordinateFrame frame;
		frame.SetFromZ(normal);

		Vec3f LoDirect(0.f);

		for (int i = 0; i < mScene.GetLightCount(); i++)
		{
			const AbstractLight* light = mScene.GetLightPtr(i);

			assert(light != nullptr);

			auto [lightPoint, intensity, lightPdf] = light->SamplePointOnLight(surfacePoint, mRandomGenerator);

			if (lightPdf <= 0.f || intensity.Max() <= 0.f) {
				continue;
			}

			const Vec3f toLight = lightPoint - surfacePoint;
			const float lightDistance = toLight.Length();

			const Vec3f worldLightDir = toLight / lightDistance;
			const Vec3f localLightDir = frame.ToLocal(worldLightDir);

			const float cosTheta = localLightDir.z;

			Ray shadowRay(surfacePoint, worldLightDir, EPSILON_RAY);

			if (!mScene.FindAnyIntersection(shadowRay, lightDistance))
			{
				LoDirect += intensity * mat.EvaluateBRDF(incomingDir, localLightDir) * cosTheta / lightPdf;
			}
		}
		return LoDirect;
	};

public:
	Rng mRandomGenerator;

	PathTracer(
		const Scene& aScene,
		int aSeed = 1234
	) :
		AbstractRenderer(aScene), mRandomGenerator(aSeed)
	{
	}

	std::tuple<Vec3f, float> EvaluateMaterial(const Vec3f& surfacePoint, const Vec3f& incomingDir, const Material& material, const CoordinateFrame& frame) {
		auto [localDir, brdf, pdf] = material.SampleReflectedDirection(incomingDir, mRandomGenerator);

		if (pdf <= 0.f || localDir.z <= 0.f) {
			return { {0.f}, 0.f };
		}

		const Vec3f worldDir = frame.ToWorld(localDir);

		Ray reflectedRay(surfacePoint, worldDir, EPSILON_RAY);

		auto reflectedIntersection = mScene.FindClosestIntersection(reflectedRay);

		Vec3f Li(0.f);

		if (reflectedIntersection) {
			if (reflectedIntersection->lightID >= 0) {
				const AbstractLight* light = mScene.GetLightPtr(reflectedIntersection->lightID);
				Li = light->Evaluate(worldDir);
			}
		}
		else {
			if (const BackgroundLight* background = mScene.GetBackground()) {
				Li = background->Evaluate(worldDir);
			}
		}

		const float cosTheta = localDir.z;

		const Vec3f Lo = Li * brdf * cosTheta / pdf;

		return { Lo, pdf };
	}

	std::tuple<Vec3f, float> EvaluateLight(const Vec3f& surfacePoint, const Vec3f& incomingDir, const Material& material, const CoordinateFrame& frame) {
		int lightCount = mScene.GetLightCount();
		int randomLightID = std::floor(mRandomGenerator.GetUniformRand() * lightCount);

		auto light = mScene.GetLightPtr(randomLightID);

		auto [lightPoint, intensity, pdf] = light->SamplePointOnLight(surfacePoint, mRandomGenerator);

		const Vec3f toLight = lightPoint - surfacePoint;
		const float lightDistance = toLight.Length();

		if (lightDistance <= 0.f) {
			return {};
		}

		const Vec3f worldLightDir = toLight / lightDistance;
		const Vec3f localLightDir = frame.ToLocal(worldLightDir);

		Ray shadowRay(surfacePoint, worldLightDir, EPSILON_RAY);

		const float cosTheta = localLightDir.z;

		if (!mScene.FindAnyIntersection(shadowRay, lightDistance))
		{
			//LoDirect += intensity * material.EvaluateBRDF(incomingDir, localLightDir) * cosTheta / pdf;
		}
		return {};

	}

	virtual void RunIteration(int iteration)
	{
		const int resolutionX = int(mScene.mCamera.mResolution.x);
		const int resolutionY = int(mScene.mCamera.mResolution.y);

		for (int pixelID = 0; pixelID < resolutionX * resolutionY; pixelID++)
		{
			const int x = pixelID % resolutionX;
			const int y = pixelID / resolutionX;

			const Vec2f sample = Vec2f(float(x), float(y)) + mRandomGenerator.GetVec2f();

			Ray ray = mScene.mCamera.GenerateRay(sample);

			auto intersection = mScene.FindClosestIntersection(ray);

			if (!intersection) {
				if (const BackgroundLight* background = mScene.GetBackground()) {
					mFramebuffer.AddColor(sample, background->Evaluate(ray.direction));
				}
				continue;
			}

			if (intersection->lightID >= 0) {
				const AbstractLight* light = mScene.GetLightPtr(intersection->lightID);
				mFramebuffer.AddColor(sample, light->Evaluate(ray.direction));
				continue;
			}

			const Vec3f surfacePoint = ray.origin + ray.direction * intersection->distance;

			const Material& mat = mScene.GetMaterial(intersection->materialID);

			CoordinateFrame frame;
			frame.SetFromZ(intersection->normal);

			const Vec3f incomingDir = frame.ToLocal(-ray.direction);

			auto [materialContribution, materialPdf] = EvaluateMaterial(surfacePoint, incomingDir, mat, frame);
			auto [lightContribution, lightPdf] = EvaluateLight(surfacePoint, incomingDir, mat, frame);

			float totalPdf = materialPdf + lightPdf;
			float materialWeight = materialPdf / totalPdf;
			float lightWeight = lightPdf / totalPdf;

			Vec3f Lo = materialContribution * materialWeight + lightContribution * lightWeight;

			mFramebuffer.AddColor(sample, Lo);
		}

		mIterations++;
	}
};
